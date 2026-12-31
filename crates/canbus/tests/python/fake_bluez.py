"""BlueZ with a few Bluetooth devices, on a D-Bus of its own, for the tests of ble:// channels.

    fake_bluez.py PORT_FILE COMMAND...

Runs the command so that it finds this in place of the system's BlueZ. What is written to the device named
"OBDLink CX" goes to the TCP port in PORT_FILE, which has to be there when something connects, and what comes from
there is notified. The device disconnects when the TCP connection ends. With BLUETOOTH_OFF
in the environment, Bluetooth is off, and it fails if anyone switches it on. Needs dbus-fast and dbus-daemon.
"""

import asyncio
import os
import subprocess
import sys

from dbus_fast import DBusError, PropertyAccess
from dbus_fast.aio import MessageBus
from dbus_fast.service import ServiceInterface, dbus_method, dbus_property

CHUNK = 20  # The room in a packet, as with real devices that didn't agree on more
ADAPTER = '/org/bluez/hci0'


def uuid(short):
    return f'0000{short:04x}-0000-1000-8000-00805f9b34fb'


def interface(name, signatures, methods=()):
    """A class for an interface with these properties, whose values are in `values`."""

    def constant(key, signature):
        def getter(self):
            return self.values[key]

        getter.__name__ = key
        getter.__annotations__ = {'return': signature}
        return dbus_property(access=PropertyAccess.READ)(getter)

    def __init__(self, **values):
        ServiceInterface.__init__(self, name)
        self.values = values

    def change(self, **values):
        self.values.update(values)
        self.emit_properties_changed(values)

    members = {key: constant(key, signature) for key, signature in signatures.items()}
    return type(name.rsplit('.')[-1], (ServiceInterface,), {**members, '__init__': __init__, 'change': change})


Service = interface('org.bluez.GattService1', {'UUID': 's', 'Primary': 'b', 'Device': 'o', 'Includes': 'ao'})


class Characteristic(
    interface(
        'org.bluez.GattCharacteristic1',
        {'UUID': 's', 'Service': 'o', 'Value': 'ay', 'Notifying': 'b', 'Flags': 'as', 'MTU': 'q'},
    )
):
    device = None

    @dbus_method()
    def StartNotify(self):
        assert 'notify' in self.values['Flags']
        self.change(Notifying=True)

    @dbus_method()
    def StopNotify(self):
        self.change(Notifying=False)

    @dbus_method()
    def WriteValue(self, value: 'ay', options: 'a{sv}'):
        kind = {'command': 'write-without-response', 'request': 'write'}[options['type'].value]
        if kind not in self.values['Flags'] or len(value) > CHUNK:
            raise DBusError('org.bluez.Error.Failed', f'{kind} of {len(value)} bytes')
        self.device.adapter_end.write(bytes(value))


class Device(
    interface(
        'org.bluez.Device1',
        {
            'Address': 's',
            'AddressType': 's',
            'Alias': 's',
            'Name': 's',
            'Paired': 'b',
            'Trusted': 'b',
            'Blocked': 'b',
            'LegacyPairing': 'b',
            'Connected': 'b',
            'ServicesResolved': 'b',
            'UUIDs': 'as',
            'Adapter': 'o',
        },
    )
):
    def __init__(self, bus, number, name, services=(), classic=False):
        super().__init__(
            Address=f'AA:BB:CC:DD:EE:{number:02X}',
            AddressType='public',
            Alias=name,
            Name=name,
            Paired=False,
            Trusted=False,
            Blocked=False,
            LegacyPairing=False,
            Connected=False,
            ServicesResolved=False,
            UUIDs=[uuid(service) for service in services],
            Adapter=ADAPTER,
        )
        self.bus, self.classic = bus, classic
        self.path = f'{ADAPTER}/dev_{self.values["Address"].replace(":", "_")}'
        self.adapter_end = None

    @dbus_method()
    async def Connect(self):
        if self.classic:
            raise DBusError('org.bluez.Error.BREDR.ProfileUnavailable', 'No more profiles to connect to')
        with open(sys.argv[1]) as file:
            reader, self.adapter_end = await asyncio.open_connection('127.0.0.1', int(file.read()))
        self.change(Connected=True)
        # Generic attributes, which every device has, and the adapter's.
        self.notify = None
        for service, characteristics in (
            (0x1801, {0x2A05: ['indicate'], 0x2B29: ['read', 'write']}),
            (0xFFF0, {0xFFF1: ['notify'], 0xFFF2: ['write', 'write-without-response']}),
        ):
            path = f'{self.path}/service{service:04x}'
            self.bus.export(path, Service(UUID=uuid(service), Primary=True, Device=self.path, Includes=[]))
            for number, flags in characteristics.items():
                characteristic = Characteristic(
                    UUID=uuid(number), Service=path, Value=b'', Notifying=False, Flags=flags, MTU=23
                )
                characteristic.device = self
                self.bus.export(f'{path}/char{number:04x}', characteristic)
                if number == 0xFFF1:
                    self.notify = characteristic
        self.reading = asyncio.create_task(self.pass_on(reader))
        await asyncio.sleep(0.1)
        self.change(ServicesResolved=True)

    async def pass_on(self, reader):
        while data := await reader.read(CHUNK):
            if self.notify.values['Notifying']:
                self.notify.change(Value=data)
        self.gone()

    def gone(self):
        if self.values['Connected']:
            self.adapter_end.close()
            for service in (0x1801, 0xFFF0):
                self.bus.unexport(f'{self.path}/service{service:04x}')
            for number in (0x2A05, 0x2B29):
                self.bus.unexport(f'{self.path}/service1801/char{number:04x}')
            for number in (0xFFF1, 0xFFF2):
                self.bus.unexport(f'{self.path}/servicefff0/char{number:04x}')
            self.change(ServicesResolved=False, Connected=False)

    @dbus_method()
    def Disconnect(self):
        self.gone()


class Seen(Device):
    """One that is in range. BlueZ remembers others too, which don't have this property."""

    @dbus_property(access=PropertyAccess.READ)
    def RSSI(self) -> 'n':
        return -60


class Adapter(
    interface(
        'org.bluez.Adapter1',
        {
            'Address': 's',
            'AddressType': 's',
            'Name': 's',
            'Alias': 's',
            'Discovering': 'b',
            'Modalias': 's',
        },
    )
):
    devices = None
    powered = True
    switched = False

    @dbus_property()
    def Powered(self) -> 'b':
        return self.powered

    @Powered.setter
    def Powered(self, value: 'b'):
        self.switched |= value != self.powered

    @dbus_method()
    def SetDiscoveryFilter(self, properties: 'a{sv}'):
        pass

    @dbus_method()
    def StartDiscovery(self):
        self.change(Discovering=True)
        asyncio.get_running_loop().call_later(0.3, self.discover)

    def discover(self):
        devices, self.devices = self.devices, []
        for device in devices:
            device.bus.export(device.path, device)

    @dbus_method()
    def StopDiscovery(self):
        self.change(Discovering=False)


async def main():
    daemon = subprocess.Popen(
        ['dbus-daemon', '--session', '--nofork', '--nopidfile', '--print-address'], stdout=subprocess.PIPE, text=True
    )
    try:
        address = daemon.stdout.readline().strip()
        bus = await MessageBus(address).connect()
        adapter = Adapter(
            Address='00:11:22:33:44:55',
            AddressType='public',
            Name='fake',
            Alias='fake',
            Discovering=False,
            Modalias='usb:v1D6Bp0246d0540',
        )
        adapter.devices = [
            Seen(bus, 1, 'OBDLink CX', [0xFFF0]),
            Seen(bus, 2, 'Headphones', [0x180F]),
            Device(bus, 3, 'Old OBD'),
            Seen(bus, 4, 'Dual OBD', classic=True),
        ]
        bus.export(ADAPTER, adapter)
        adapter.powered = 'BLUETOOTH_OFF' not in os.environ
        await bus.request_name('org.bluez')
        command = await asyncio.create_subprocess_exec(
            *sys.argv[2:], env={**os.environ, 'DBUS_SYSTEM_BUS_ADDRESS': address}
        )
        status = await asyncio.wait_for(command.wait(), 100)
        bus.disconnect()
        return status or adapter.switched
    finally:
        daemon.terminate()
        daemon.wait()


sys.exit(asyncio.run(main()))
