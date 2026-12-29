"""Exact bit timings: `BitTiming` for classic CAN and `BitTimingFd` for CAN FD.

Both are mappings of their arguments, so `**timing` gives them to something else.
"""

from __future__ import annotations

from collections.abc import Iterator, Mapping
from typing import TYPE_CHECKING, ClassVar

from . import _native

if TYPE_CHECKING:
    from typing_extensions import Self


class _Timing(Mapping[str, int]):
    """What both kinds have in common."""

    _names: ClassVar[tuple[str, ...]]

    def __init__(self, values: list[int], strict: bool) -> None:
        _check(values)
        _native.timing_validate(values, strict)
        self._values = values

    @classmethod
    def _from_values(cls, values: list[int]) -> Self:
        """One whose values come from the native part, which made sure of them."""
        self = cls.__new__(cls)
        self._values = values
        return self

    def oscillator_tolerance(
        self, node_loop_delay_ns: float = 250.0, bus_length_m: float = 10.0
    ) -> float:
        """How far the clocks of the nodes may be off, in percent.

        :param node_loop_delay_ns: how long a node's transceiver takes, there and back.
        """
        return _native.timing_tolerance(self._values, node_loop_delay_ns, bus_length_m)

    def recreate_with_f_clock(self, f_clock: int) -> Self:
        """The same bitrates and sample points with another clock.

        :raises ValueError: if that is not possible.
        """
        return self._from_values(_native.timing_with_clock(self._values, f_clock))

    def __getitem__(self, key: str) -> int:
        try:
            return self._values[self._names.index(key)]
        except ValueError:
            raise KeyError(key) from None

    def __len__(self) -> int:
        return len(self._names)

    def __iter__(self) -> Iterator[str]:
        return iter(self._names)

    def __eq__(self, other: object) -> bool:
        if not isinstance(other, type(self)):
            return NotImplemented
        return self._values == other._values

    def __hash__(self) -> int:
        return hash(tuple(self._values))

    def __repr__(self) -> str:
        values = ", ".join(f"{name}={value}" for name, value in self.items())
        return f"rust_can.{type(self).__name__}({values})"

    @property
    def f_clock(self) -> int:
        """The frequency of the controller's clock, in Hz."""
        return self._values[0]


def _check(values: list[int]) -> None:
    # The native part has unsigned numbers.
    if not all(0 <= value <= 0xFFFFFFFF for value in values):
        raise ValueError("the values of a bit timing can't be negative, nor that large")


def _tq(f_clock: int, brp: int) -> int:
    """The length of a time quantum, in nanoseconds."""
    return round(brp / f_clock * 1e9)


def _megahertz(f_clock: int) -> str:
    return f"{f_clock / 1e6:g}MHz"


class BitTiming(_Timing):
    """The bit timing of classic CAN."""

    _names = ("f_clock", "brp", "tseg1", "tseg2", "sjw", "nof_samples")

    def __init__(
        self,
        f_clock: int,
        brp: int,
        tseg1: int,
        tseg2: int,
        sjw: int,
        nof_samples: int = 1,
        strict: bool = False,
    ) -> None:
        """
        :param f_clock: the frequency of the controller's clock, in Hz.
        :param brp: the prescaler: how many clocks a time quantum has.
        :param tseg1: time quanta before the sample point, without the first one.
        :param tseg2: time quanta after the sample point.
        :param sjw: how many time quanta it may move to stay in step.
        :param nof_samples: 1 or 3.
        :param strict: whether to refuse what an SJA1000 can't do.
        :raises ValueError: if this is not possible.
        """
        super().__init__([f_clock, brp, tseg1, tseg2, sjw, nof_samples], strict)

    @classmethod
    def from_bitrate_and_segments(
        cls,
        f_clock: int,
        bitrate: int,
        tseg1: int,
        tseg2: int,
        sjw: int,
        nof_samples: int = 1,
        strict: bool = False,
    ) -> Self:
        """Finds the prescaler for a bitrate."""
        values = [f_clock, bitrate, tseg1, tseg2, sjw, nof_samples]
        _check(values)
        values = _native.timing_from_bitrate(values)
        _native.timing_validate(values, strict)
        return cls._from_values(values)

    @classmethod
    def from_registers(cls, f_clock: int, btr0: int, btr1: int) -> Self:
        """Reads the registers BTR0 and BTR1 of an SJA1000."""
        if not (0 <= btr0 < 2**16 and 0 <= btr1 < 2**16):
            raise ValueError("the registers have 16 bits at most")
        # Only the lower byte counts.
        values = _native.timing_from_registers(f_clock, btr0 & 0xFF, btr1 & 0xFF)
        return cls._from_values(values)

    @classmethod
    def iterate_from_sample_point(
        cls, f_clock: int, bitrate: int, sample_point: float = 69.0
    ) -> Iterator[Self]:
        """Every timing for a bitrate that has about this sample point, in percent."""
        _check([f_clock, bitrate])
        found = _native.timing_from_sample_point(f_clock, (bitrate, sample_point), None, False)
        return map(cls._from_values, found)

    @classmethod
    def from_sample_point(cls, f_clock: int, bitrate: int, sample_point: float = 69.0) -> Self:
        """The timing that is closest to the sample point, in percent.

        :raises ValueError: if there is none for the bitrate.
        """
        _check([f_clock, bitrate])
        found = _native.timing_from_sample_point(f_clock, (bitrate, sample_point), None, True)
        return cls._from_values(found[0])

    @property
    def bitrate(self) -> int:
        """In bit/s."""
        return round(self.f_clock / (self.nbt * self.brp))

    @property
    def brp(self) -> int:
        """The prescaler."""
        return self._values[1]

    @property
    def tseg1(self) -> int:
        """Time quanta before the sample point, without the first one."""
        return self._values[2]

    @property
    def tseg2(self) -> int:
        """Time quanta after the sample point."""
        return self._values[3]

    @property
    def sjw(self) -> int:
        """The synchronisation jump width, in time quanta."""
        return self._values[4]

    @property
    def nof_samples(self) -> int:
        """How often each bit is sampled: 1 or 3 times."""
        return self._values[5]

    @property
    def tq(self) -> int:
        """The length of a time quantum, in nanoseconds."""
        return _tq(self.f_clock, self.brp)

    @property
    def nbt(self) -> int:
        """Time quanta in a bit."""
        return 1 + self.tseg1 + self.tseg2

    @property
    def sample_point(self) -> float:
        """In percent of a bit."""
        return 100.0 * (1 + self.tseg1) / self.nbt

    @property
    def btr0(self) -> int:
        """The register BTR0 of an SJA1000."""
        return _native.timing_btr(self._values)[0]

    @property
    def btr1(self) -> int:
        """The register BTR1 of an SJA1000."""
        return _native.timing_btr(self._values)[1]

    def __str__(self) -> str:
        return (
            f"BR: {self.bitrate:_} bit/s, SP: {self.sample_point:.2f}%, BRP: {self.brp}, "
            f"TSEG1: {self.tseg1}, TSEG2: {self.tseg2}, SJW: {self.sjw}, "
            f"BTR: {self.btr0:02X}{self.btr1:02X}h, CLK: {_megahertz(self.f_clock)}"
        )


class BitTimingFd(_Timing):
    """The bit timings of CAN FD: `nom_` for the arbitration phase, `data_` for the data."""

    _names = (
        "f_clock",
        "nom_brp",
        "nom_tseg1",
        "nom_tseg2",
        "nom_sjw",
        "data_brp",
        "data_tseg1",
        "data_tseg2",
        "data_sjw",
    )

    def __init__(
        self,
        f_clock: int,
        nom_brp: int,
        nom_tseg1: int,
        nom_tseg2: int,
        nom_sjw: int,
        data_brp: int,
        data_tseg1: int,
        data_tseg2: int,
        data_sjw: int,
        strict: bool = False,
    ) -> None:
        """The arguments are those of :class:`BitTiming`, once for each phase.

        :param strict: whether to refuse what not every controller can do.
        :raises ValueError: if this is not possible.
        """
        nominal = [nom_brp, nom_tseg1, nom_tseg2, nom_sjw]
        data = [data_brp, data_tseg1, data_tseg2, data_sjw]
        super().__init__([f_clock, *nominal, *data], strict)

    @classmethod
    def from_bitrate_and_segments(
        cls,
        f_clock: int,
        nom_bitrate: int,
        nom_tseg1: int,
        nom_tseg2: int,
        nom_sjw: int,
        data_bitrate: int,
        data_tseg1: int,
        data_tseg2: int,
        data_sjw: int,
        strict: bool = False,
    ) -> Self:
        """Finds the prescalers for the bitrates."""
        nominal = [nom_bitrate, nom_tseg1, nom_tseg2, nom_sjw]
        data = [data_bitrate, data_tseg1, data_tseg2, data_sjw]
        values = [f_clock, *nominal, *data]
        _check(values)
        values = _native.timing_from_bitrate(values)
        _native.timing_validate(values, strict)
        return cls._from_values(values)

    @classmethod
    def iterate_from_sample_point(
        cls,
        f_clock: int,
        nom_bitrate: int,
        nom_sample_point: float,
        data_bitrate: int,
        data_sample_point: float,
    ) -> Iterator[Self]:
        """Every timing for the bitrates that has about these sample points, in percent."""
        _check([f_clock, nom_bitrate, data_bitrate])
        found = _native.timing_from_sample_point(
            f_clock, (nom_bitrate, nom_sample_point), (data_bitrate, data_sample_point), False
        )
        return map(cls._from_values, found)

    @classmethod
    def from_sample_point(
        cls,
        f_clock: int,
        nom_bitrate: int,
        nom_sample_point: float,
        data_bitrate: int,
        data_sample_point: float,
    ) -> Self:
        """The timing that is closest to the sample points, in percent.

        :raises ValueError: if there is none for the bitrates.
        """
        _check([f_clock, nom_bitrate, data_bitrate])
        found = _native.timing_from_sample_point(
            f_clock, (nom_bitrate, nom_sample_point), (data_bitrate, data_sample_point), True
        )
        return cls._from_values(found[0])

    @property
    def nom_bitrate(self) -> int:
        """The bitrate of the arbitration phase, in bit/s."""
        return round(self.f_clock / (self.nbt * self.nom_brp))

    @property
    def nom_brp(self) -> int:
        """The prescaler of the arbitration phase."""
        return self._values[1]

    @property
    def nom_tseg1(self) -> int:
        """Time quanta before the sample point, without the first one."""
        return self._values[2]

    @property
    def nom_tseg2(self) -> int:
        """Time quanta after the sample point."""
        return self._values[3]

    @property
    def nom_sjw(self) -> int:
        """The synchronisation jump width of the arbitration phase."""
        return self._values[4]

    @property
    def nom_tq(self) -> int:
        """The length of a time quantum of the arbitration phase, in nanoseconds."""
        return _tq(self.f_clock, self.nom_brp)

    @property
    def nbt(self) -> int:
        """Time quanta in a bit of the arbitration phase."""
        return 1 + self.nom_tseg1 + self.nom_tseg2

    @property
    def nom_sample_point(self) -> float:
        """The sample point of the arbitration phase, in percent."""
        return 100.0 * (1 + self.nom_tseg1) / self.nbt

    @property
    def data_bitrate(self) -> int:
        """The bitrate of the data phase, in bit/s."""
        return round(self.f_clock / (self.dbt * self.data_brp))

    @property
    def data_brp(self) -> int:
        """The prescaler of the data phase."""
        return self._values[5]

    @property
    def data_tseg1(self) -> int:
        """Time quanta before the sample point, without the first one."""
        return self._values[6]

    @property
    def data_tseg2(self) -> int:
        """Time quanta after the sample point."""
        return self._values[7]

    @property
    def data_sjw(self) -> int:
        """The synchronisation jump width of the data phase."""
        return self._values[8]

    @property
    def data_tq(self) -> int:
        """The length of a time quantum of the data phase, in nanoseconds."""
        return _tq(self.f_clock, self.data_brp)

    @property
    def dbt(self) -> int:
        """Time quanta in a bit of the data phase."""
        return 1 + self.data_tseg1 + self.data_tseg2

    @property
    def data_sample_point(self) -> float:
        """The sample point of the data phase, in percent."""
        return 100.0 * (1 + self.data_tseg1) / self.dbt

    def __str__(self) -> str:
        return (
            f"NBR: {self.nom_bitrate:_} bit/s, NSP: {self.nom_sample_point:.2f}%, "
            f"NBRP: {self.nom_brp}, NTSEG1: {self.nom_tseg1}, NTSEG2: {self.nom_tseg2}, "
            f"NSJW: {self.nom_sjw}, DBR: {self.data_bitrate:_} bit/s, "
            f"DSP: {self.data_sample_point:.2f}%, DBRP: {self.data_brp}, "
            f"DTSEG1: {self.data_tseg1}, DTSEG2: {self.data_tseg2}, DSJW: {self.data_sjw}, "
            f"CLK: {_megahertz(self.f_clock)}"
        )
