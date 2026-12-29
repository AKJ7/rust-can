//! `Authentication` (`0x29`): with certificates, or by answering a challenge.
//!
//! What is signed and how is up to the manufacturer, so this crate only carries the data. The
//! layouts are those of `udsoncan` and AUTOSAR's specification.

use alloc::vec::Vec;

use crate::codec::{Reader, put_prefixed};
use crate::error::{Result, UdsError};

/// The name of an algorithm: its object identifier, from the left, filled up with zeros.
pub type Algorithm = [u8; 16];

/// A step of an authentication.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum AuthenticationRequest {
    /// `0x00`: end it.
    Deauthenticate,
    /// `0x01`: the client shows its certificate.
    VerifyCertificate {
        /// What kind of session key is wanted; 0 for none.
        configuration: u8,
        /// The certificate of the client.
        certificate: Vec<u8>,
        /// A challenge for the server, usually empty.
        challenge: Vec<u8>,
    },
    /// `0x02`: the same, and the server has to show its own.
    VerifyCertificateBoth {
        /// What kind of session key is wanted; 0 for none.
        configuration: u8,
        /// The certificate of the client.
        certificate: Vec<u8>,
        /// The challenge that the server has to sign.
        challenge: Vec<u8>,
    },
    /// `0x03`: the client proves that the certificate is its own.
    ProveOwnership {
        /// The signature of the server's challenge.
        proof: Vec<u8>,
        /// For a session key.
        ephemeral_key: Vec<u8>,
    },
    /// `0x04`: another certificate, for what the identifier says.
    TransmitCertificate {
        /// What it is for.
        id: u16,
        /// The certificate.
        certificate: Vec<u8>,
    },
    /// `0x05`: ask for a challenge.
    RequestChallenge {
        /// What kind of session key is wanted; 0 for none.
        configuration: u8,
        /// How it will be answered.
        algorithm: Algorithm,
    },
    /// `0x06`: answer the challenge.
    AnswerChallenge(Proof),
    /// `0x07`: answer it, and give the server one.
    AnswerChallengeBoth(Proof),
    /// `0x08`: which of these ways the server knows.
    Configuration,
}

/// The answer to a challenge.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
#[allow(clippy::exhaustive_structs)] // all that the message has
pub struct Proof {
    /// How it was made.
    pub algorithm: Algorithm,
    /// The answer.
    pub proof: Vec<u8>,
    /// A challenge for the server, or empty.
    pub challenge: Vec<u8>,
    /// What the server asked for besides, or empty.
    pub additional: Vec<u8>,
}

impl AuthenticationRequest {
    /// The sub-function.
    pub const fn task(&self) -> u8 {
        match self {
            Self::Deauthenticate => 0,
            Self::VerifyCertificate { .. } => 1,
            Self::VerifyCertificateBoth { .. } => 2,
            Self::ProveOwnership { .. } => 3,
            Self::TransmitCertificate { .. } => 4,
            Self::RequestChallenge { .. } => 5,
            Self::AnswerChallenge(_) => 6,
            Self::AnswerChallengeBoth(_) => 7,
            Self::Configuration => 8,
        }
    }

    pub(crate) fn put(&self, to: &mut Vec<u8>) -> Result<()> {
        match self {
            Self::Deauthenticate | Self::Configuration => Ok(()),
            Self::VerifyCertificate {
                configuration,
                certificate,
                challenge,
            }
            | Self::VerifyCertificateBoth {
                configuration,
                certificate,
                challenge,
            } => {
                to.push(*configuration);
                put_prefixed(to, certificate, "certificate")?;
                put_prefixed(to, challenge, "challenge")
            }
            Self::ProveOwnership {
                proof,
                ephemeral_key,
            } => {
                put_prefixed(to, proof, "proof")?;
                put_prefixed(to, ephemeral_key, "ephemeral key")
            }
            Self::TransmitCertificate { id, certificate } => {
                to.extend(id.to_be_bytes());
                put_prefixed(to, certificate, "certificate")
            }
            Self::RequestChallenge {
                configuration,
                algorithm,
            } => {
                to.push(*configuration);
                to.extend(algorithm);
                Ok(())
            }
            Self::AnswerChallenge(proof) | Self::AnswerChallengeBoth(proof) => {
                to.extend(proof.algorithm);
                put_prefixed(to, &proof.proof, "proof")?;
                put_prefixed(to, &proof.challenge, "challenge")?;
                put_prefixed(to, &proof.additional, "additional parameter")
            }
        }
    }

    pub(crate) fn read(task: u8, r: &mut Reader<'_>) -> Result<Self> {
        Ok(match task {
            0 => Self::Deauthenticate,
            1 | 2 => {
                let configuration = r.u8("configuration")?;
                let certificate = r.prefixed("certificate")?;
                let challenge = r.prefixed("challenge")?;
                if task == 1 {
                    Self::VerifyCertificate {
                        configuration,
                        certificate,
                        challenge,
                    }
                } else {
                    Self::VerifyCertificateBoth {
                        configuration,
                        certificate,
                        challenge,
                    }
                }
            }
            3 => Self::ProveOwnership {
                proof: r.prefixed("proof")?,
                ephemeral_key: r.prefixed("ephemeral key")?,
            },
            4 => Self::TransmitCertificate {
                id: r.u16("certificate evaluation")?,
                certificate: r.prefixed("certificate")?,
            },
            5 => Self::RequestChallenge {
                configuration: r.u8("configuration")?,
                algorithm: algorithm(r)?,
            },
            6 | 7 => {
                let proof = Proof {
                    algorithm: algorithm(r)?,
                    proof: r.prefixed("proof")?,
                    challenge: r.prefixed("challenge")?,
                    additional: r.prefixed("additional parameter")?,
                };
                if task == 6 {
                    Self::AnswerChallenge(proof)
                } else {
                    Self::AnswerChallengeBoth(proof)
                }
            }
            8 => Self::Configuration,
            _ => return Err(unknown(task)),
        })
    }
}

fn algorithm(r: &mut Reader<'_>) -> Result<Algorithm> {
    let mut algorithm = [0; 16];
    algorithm.copy_from_slice(r.take(16, "algorithm")?);
    Ok(algorithm)
}

fn unknown(task: u8) -> UdsError {
    UdsError::malformed(alloc::format!(
        "there is no authentication task {task:#04X}"
    ))
}

/// The answer to an [`AuthenticationRequest`]. What a task doesn't have is empty.
#[derive(Debug, Clone, PartialEq, Eq, Hash, Default)]
#[non_exhaustive]
pub struct AuthenticationResponse {
    /// The sub-function that is answered.
    pub task: u8,
    /// What came of it: such as `0x11`, the ownership has to be proved, or `0x12`, the
    /// authentication is complete.
    pub result: u8,
    /// The challenge of the server.
    pub challenge: Vec<u8>,
    /// The certificate of the server.
    pub certificate: Vec<u8>,
    /// The signature of the client's challenge.
    pub proof: Vec<u8>,
    /// For a session key.
    pub ephemeral_key: Vec<u8>,
    /// About the session key.
    pub session_key: Vec<u8>,
    /// The algorithm of the server.
    pub algorithm: Algorithm,
    /// What the server needs besides the proof.
    pub needed: Vec<u8>,
}

impl AuthenticationResponse {
    /// An answer with this result and nothing else.
    pub fn new(task: u8, result: u8) -> Self {
        Self {
            task,
            result,
            ..Self::default()
        }
    }

    pub(crate) fn put(&self, to: &mut Vec<u8>) -> Result<()> {
        to.push(self.result);
        match self.task {
            1 => {
                put_prefixed(to, &self.challenge, "challenge")?;
                put_prefixed(to, &self.ephemeral_key, "ephemeral key")
            }
            2 => {
                put_prefixed(to, &self.challenge, "challenge")?;
                put_prefixed(to, &self.certificate, "certificate")?;
                put_prefixed(to, &self.proof, "proof")?;
                put_prefixed(to, &self.ephemeral_key, "ephemeral key")
            }
            3 => put_prefixed(to, &self.session_key, "session key"),
            5 => {
                to.extend(self.algorithm);
                put_prefixed(to, &self.challenge, "challenge")?;
                put_prefixed(to, &self.needed, "needed parameter")
            }
            6 => {
                to.extend(self.algorithm);
                put_prefixed(to, &self.session_key, "session key")
            }
            7 => {
                to.extend(self.algorithm);
                put_prefixed(to, &self.proof, "proof")?;
                put_prefixed(to, &self.session_key, "session key")
            }
            _ => Ok(()),
        }
    }

    pub(crate) fn read(task: u8, r: &mut Reader<'_>) -> Result<Self> {
        let mut response = Self::new(task, r.u8("result")?);
        match task {
            0 | 4 | 8 => {}
            1 => {
                response.challenge = r.prefixed("challenge")?;
                response.ephemeral_key = r.prefixed("ephemeral key")?;
            }
            2 => {
                response.challenge = r.prefixed("challenge")?;
                response.certificate = r.prefixed("certificate")?;
                response.proof = r.prefixed("proof")?;
                response.ephemeral_key = r.prefixed("ephemeral key")?;
            }
            3 => response.session_key = r.prefixed("session key")?,
            5 => {
                response.algorithm = algorithm(r)?;
                response.challenge = r.prefixed("challenge")?;
                response.needed = r.prefixed("needed parameter")?;
            }
            6 | 7 => {
                response.algorithm = algorithm(r)?;
                if task == 7 {
                    response.proof = r.prefixed("proof")?;
                }
                response.session_key = r.prefixed("session key")?;
            }
            _ => return Err(unknown(task)),
        }
        Ok(response)
    }
}
