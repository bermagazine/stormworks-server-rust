//! Admission checks for a `c2s_handshake`, following the order of the
//! original's handler (`sub_140694E20`, `case 1`).
//!
//! The account id is the identity the transport reports for the connection; it
//! is never taken from the message itself.

use crate::config::ServerConfig;
use sw_proto::{ClientHandshake, FailReason, PROTOCOL_VERSION};

/// Checks an auth ticket against the platform. The original decodes the
/// handshake's hex ticket and passes it, with the connection's account id, to
/// the Steam auth-session API; a non-zero result fails the handshake.
pub trait TicketVerifier {
    /// Starts an auth session for `account_id` with its ticket; `true` when
    /// the platform accepted it.
    fn verify(&self, ticket: &[u8], account_id: u64) -> bool;

    /// Ends the auth session of a peer that left. Called once for every
    /// account whose `verify` returned `true`.
    fn end(&self, _account_id: u64) {}
}

/// Verifier for builds without a platform backend: accepts nobody.
pub struct RejectAll;

impl TicketVerifier for RejectAll {
    fn verify(&self, _ticket: &[u8], _account_id: u64) -> bool {
        false
    }
}

pub const DLC_WEAPONS: u32 = 1;
pub const DLC_ARID: u32 = 2;
pub const DLC_SPACE: u32 = 4;

/// DLC bits the server requires, in the layout of the handshake flags. The
/// bit-to-DLC mapping follows the order of the config keys and is inferred.
pub fn server_dlc_flags(cfg: &ServerConfig) -> u32 {
    (if cfg.dlc_weapons { DLC_WEAPONS } else { 0 })
        | (if cfg.dlc_arid { DLC_ARID } else { 0 })
        | (if cfg.dlc_space { DLC_SPACE } else { 0 })
}

/// Decodes an uppercase/lowercase hex string; `None` on odd length or a
/// non-hex character. (The original maps unknown characters to 0; a ticket
/// mangled that way fails verification anyway.)
pub fn decode_hex(s: &[u8]) -> Option<Vec<u8>> {
    if s.len() % 2 != 0 {
        return None;
    }
    fn nibble(c: u8) -> Option<u8> {
        match c {
            b'0'..=b'9' => Some(c - b'0'),
            b'A'..=b'F' => Some(c - b'A' + 10),
            b'a'..=b'f' => Some(c - b'a' + 10),
            _ => None,
        }
    }
    s.chunks_exact(2).map(|p| Some(nibble(p[0])? << 4 | nibble(p[1])?)).collect()
}

/// Decides whether a handshake is admitted.
///
/// `connected` lists the account ids of peers that already completed their
/// handshake. Returns the first failing check; the original evaluates them in
/// the same order.
///
/// Differences from the original, all on the strict side:
/// * a client version starting with `d` is not exempt from the version check;
/// * reason 4 is never produced (it depends on a flag not yet understood).
pub fn evaluate(
    cfg: &ServerConfig,
    hs: &ClientHandshake,
    account_id: u64,
    connected: &[u64],
    verifier: &dyn TicketVerifier,
) -> Result<(), FailReason> {
    if hs.version != PROTOCOL_VERSION.as_bytes() {
        return Err(FailReason::VersionMismatch);
    }
    if connected.len() >= cfg.max_players.max(0) as usize {
        return Err(FailReason::ServerFull);
    }
    let required = server_dlc_flags(cfg);
    if hs.dlc_flags & required != required {
        return Err(FailReason::MissingDlc);
    }
    if !cfg.whitelist.is_empty() && !cfg.whitelist.contains(&account_id) {
        return Err(FailReason::NotWhitelisted);
    }
    if cfg.blacklist.contains(&account_id) {
        return Err(FailReason::Banned);
    }
    if !cfg.password.is_empty() {
        if hs.password.is_empty() {
            return Err(FailReason::PasswordRequired);
        }
        if hs.password != cfg.password.as_bytes() {
            return Err(FailReason::WrongPassword);
        }
    }
    if connected.contains(&account_id) {
        return Err(FailReason::AlreadyConnected);
    }
    match decode_hex(&hs.auth_ticket_hex) {
        Some(ticket) if !ticket.is_empty() && verifier.verify(&ticket, account_id) => Ok(()),
        _ => Err(FailReason::AuthFailed),
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// Test double: accepts exactly one ticket for one account.
    pub(crate) struct OneTicket {
        pub ticket: Vec<u8>,
        pub account_id: u64,
    }

    impl TicketVerifier for OneTicket {
        fn verify(&self, ticket: &[u8], account_id: u64) -> bool {
            ticket == self.ticket && account_id == self.account_id
        }
    }

    /// Test double: accepts every ticket.
    pub(crate) struct AnyTicket;

    impl TicketVerifier for AnyTicket {
        fn verify(&self, _: &[u8], _: u64) -> bool {
            true
        }
    }

    const ACCOUNT: u64 = 42;

    fn verifier() -> OneTicket {
        OneTicket { ticket: vec![0xDE, 0xAD, 0xBE, 0xEF], account_id: ACCOUNT }
    }

    pub(crate) fn good_handshake() -> ClientHandshake {
        ClientHandshake {
            name: b"player".to_vec(),
            version: PROTOCOL_VERSION.as_bytes().to_vec(),
            password: Vec::new(),
            auth_ticket_hex: b"DEADBEEF".to_vec(),
            dlc_flags: 0,
        }
    }

    fn eval(cfg: &ServerConfig, hs: &ClientHandshake, connected: &[u64]) -> Result<(), FailReason> {
        evaluate(cfg, hs, ACCOUNT, connected, &verifier())
    }

    #[test]
    fn accepts_a_valid_handshake() {
        assert_eq!(eval(&ServerConfig::default(), &good_handshake(), &[]), Ok(()));
    }

    #[test]
    fn version_must_match() {
        let mut hs = good_handshake();
        hs.version = b"v1.15.25".to_vec();
        assert_eq!(eval(&ServerConfig::default(), &hs, &[]), Err(FailReason::VersionMismatch));
        hs.version = b"dev".to_vec();
        assert_eq!(eval(&ServerConfig::default(), &hs, &[]), Err(FailReason::VersionMismatch));
    }

    #[test]
    fn full_server_refuses() {
        let cfg = ServerConfig { max_players: 2, ..ServerConfig::default() };
        assert_eq!(eval(&cfg, &good_handshake(), &[1]), Ok(()));
        assert_eq!(eval(&cfg, &good_handshake(), &[1, 2]), Err(FailReason::ServerFull));
    }

    #[test]
    fn dlc_requirements() {
        let cfg = ServerConfig { dlc_weapons: true, dlc_space: true, ..ServerConfig::default() };
        let mut hs = good_handshake();
        assert_eq!(eval(&cfg, &hs, &[]), Err(FailReason::MissingDlc));
        hs.dlc_flags = DLC_WEAPONS;
        assert_eq!(eval(&cfg, &hs, &[]), Err(FailReason::MissingDlc));
        hs.dlc_flags = DLC_WEAPONS | DLC_ARID | DLC_SPACE;
        assert_eq!(eval(&cfg, &hs, &[]), Ok(()));
    }

    #[test]
    fn whitelist_and_blacklist() {
        let cfg = ServerConfig { whitelist: vec![7], ..ServerConfig::default() };
        assert_eq!(eval(&cfg, &good_handshake(), &[]), Err(FailReason::NotWhitelisted));
        let cfg = ServerConfig { whitelist: vec![7, ACCOUNT], ..ServerConfig::default() };
        assert_eq!(eval(&cfg, &good_handshake(), &[]), Ok(()));
        let cfg = ServerConfig { blacklist: vec![ACCOUNT], ..ServerConfig::default() };
        assert_eq!(eval(&cfg, &good_handshake(), &[]), Err(FailReason::Banned));
    }

    #[test]
    fn password_checks() {
        let cfg = ServerConfig { password: "secret".to_owned(), ..ServerConfig::default() };
        let mut hs = good_handshake();
        assert_eq!(eval(&cfg, &hs, &[]), Err(FailReason::PasswordRequired));
        hs.password = b"nope".to_vec();
        assert_eq!(eval(&cfg, &hs, &[]), Err(FailReason::WrongPassword));
        hs.password = b"secret".to_vec();
        assert_eq!(eval(&cfg, &hs, &[]), Ok(()));
    }

    #[test]
    fn duplicate_account_refused() {
        assert_eq!(
            eval(&ServerConfig::default(), &good_handshake(), &[ACCOUNT]),
            Err(FailReason::AlreadyConnected)
        );
    }

    #[test]
    fn ticket_must_verify() {
        let cfg = ServerConfig::default();
        let mut hs = good_handshake();
        hs.auth_ticket_hex = b"DEADBEEE".to_vec();
        assert_eq!(eval(&cfg, &hs, &[]), Err(FailReason::AuthFailed));
        hs.auth_ticket_hex = b"XYZ".to_vec();
        assert_eq!(eval(&cfg, &hs, &[]), Err(FailReason::AuthFailed));
        hs.auth_ticket_hex = Vec::new();
        assert_eq!(eval(&cfg, &hs, &[]), Err(FailReason::AuthFailed));
        // Right ticket, wrong account.
        assert_eq!(
            evaluate(&cfg, &good_handshake(), ACCOUNT + 1, &[], &verifier()),
            Err(FailReason::AuthFailed)
        );
        assert_eq!(evaluate(&cfg, &good_handshake(), ACCOUNT, &[], &RejectAll), Err(FailReason::AuthFailed));
    }

    #[test]
    fn hex_decoding() {
        assert_eq!(decode_hex(b"00ff1A"), Some(vec![0x00, 0xFF, 0x1A]));
        assert_eq!(decode_hex(b"0"), None);
        assert_eq!(decode_hex(b"0g"), None);
        assert_eq!(decode_hex(b""), Some(Vec::new()));
    }
}
