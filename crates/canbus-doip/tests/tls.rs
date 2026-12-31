//! Encrypted connections, with certificates made for this test.

use std::path::PathBuf;
use std::sync::Arc;

use canbus_doip::rustls::crypto::{CryptoProvider, ring};
use canbus_doip::rustls::pki_types::pem::PemObject as _;
use canbus_doip::rustls::pki_types::{CertificateDer, PrivateKeyDer, ServerName};
use canbus_doip::rustls::server::WebPkiClientVerifier;
use canbus_doip::rustls::{ClientConfig, RootCertStore, ServerConfig};
use canbus_doip::{Announcement, Config, Connection, Gateway};
use canbus_uds::{Client, DataItem, Server};

fn file(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/tls")
        .join(name)
}

#[allow(deprecated)] // the provider that the workspace has; which one doesn't matter here
fn provider() -> Arc<CryptoProvider> {
    Arc::new(ring::default_provider())
}

fn client() -> canbus_doip::rustls::ConfigBuilder<ClientConfig, canbus_doip::rustls::WantsVerifier>
{
    ClientConfig::builder_with_provider(provider())
        .with_safe_default_protocol_versions()
        .unwrap()
}

fn roots() -> RootCertStore {
    let mut roots = RootCertStore::empty();
    roots
        .add(CertificateDer::from_pem_file(file("ca.pem")).unwrap())
        .unwrap();
    roots
}

fn identity(name: &str) -> (Vec<CertificateDer<'static>>, PrivateKeyDer<'static>) {
    let certificate = CertificateDer::from_pem_file(file(&format!("{name}.pem"))).unwrap();
    let key = PrivateKeyDer::from_pem_file(file(&format!("{name}.key"))).unwrap();
    (vec![certificate], key)
}

fn config(tls: ClientConfig, name: &'static str) -> Config {
    Config::default().with_tls(Arc::new(tls), ServerName::try_from(name).unwrap())
}

#[test]
fn both_sides_show_certificates() {
    let verifier = WebPkiClientVerifier::builder_with_provider(Arc::new(roots()), provider())
        .build()
        .unwrap();
    let (certificate, key) = identity("vehicle");
    let tls = ServerConfig::builder_with_provider(provider())
        .with_safe_default_protocol_versions()
        .unwrap()
        .with_client_cert_verifier(verifier)
        .with_single_cert(certificate, key)
        .unwrap();
    // More than rustls buffers at once.
    let data = vec![0x5A; 200_000];
    let engine = Server::new().with_data(0xF190, DataItem::new(data.clone()));
    let vehicle = Gateway::new(Announcement::new("", 0x1000))
        .with_server(0x1001, engine)
        .with_tls(Arc::new(tls))
        .start("127.0.0.1:0")
        .unwrap();

    let trusting = || client().with_root_certificates(roots());
    let tester = || {
        let (certificate, key) = identity("tester");
        trusting().with_client_auth_cert(certificate, key).unwrap()
    };
    let open = |config| Connection::open(vehicle.address(), config);
    let connection = open(config(tester(), "vehicle.test")).unwrap();
    let engine = Client::new(connection.target(0x1001).unwrap());
    for _ in 0..3 {
        assert_eq!(engine.read_data(0xF190).unwrap(), data);
    }

    // Another name, no certificate, one from somebody else, and no TLS.
    assert!(open(config(tester(), "other.test")).is_err());
    assert!(open(config(trusting().with_no_client_auth(), "vehicle.test")).is_err());
    let nobody = client()
        .with_root_certificates(RootCertStore::empty())
        .with_no_client_auth();
    assert!(open(config(nobody, "vehicle.test")).is_err());
    assert!(open(Config::default()).is_err());
}
