//! How a change of a vehicle's state travels.
//!
//! A client is given a vehicle's state once, whole, with the vehicle's
//! data (`s2c_set_vehicle_data`), and after that only what has changed
//! since what it was last told (`set_initial_vehicle_state`,
//! `delta_update_vehicle_state`). A change is a list of runs
//! (`sub_14014E6E0` makes one, `sub_14014E900` applies it;
//! `reference/notes/vehicle_spawn.md`, 6.2):
//!
//! ```text
//! 00, u32 n            n bytes as they were
//! 01, u32 n, n bytes   n bytes replaced by these
//! ```
//!
//! The result is always as long as what it is applied to: a state does not
//! grow or shrink.

/// The change that turns `before` into `after`. Bytes of `after` beyond
/// the length of `before` are not told, as in the original; for an empty
/// `before` there is nothing to tell.
pub fn make(before: &[u8], after: &[u8]) -> Vec<u8> {
    let len = before.len().min(after.len());
    let mut out = Vec::new();
    let mut at = 0;
    while at < len {
        let same = before[at] == after[at];
        let run = (at..len).take_while(|&i| (before[i] == after[i]) == same).count();
        out.push(u8::from(!same));
        out.extend((run as u32).to_le_bytes());
        if !same {
            out.extend(&after[at..at + run]);
        }
        at += run;
    }
    out
}

/// Applies a change to `base`. `None` for a change that does not fit: a
/// run that reaches beyond the end, or one of a kind that is none. Fewer
/// than five bytes left end the change, so that an empty change leaves
/// everything as it was.
pub fn apply(base: &[u8], delta: &[u8]) -> Option<Vec<u8>> {
    let mut out = base.to_vec();
    let (mut at, mut rest) = (0usize, delta);
    while let Some((&[kind, a, b, c, d], after)) = rest.split_first_chunk::<5>() {
        let run = u32::from_le_bytes([a, b, c, d]) as usize;
        let end = at.checked_add(run).filter(|end| *end <= out.len())?;
        rest = match kind {
            0 => after,
            1 => {
                out[at..end].copy_from_slice(after.get(..run)?);
                &after[run..]
            }
            _ => return None,
        };
        at = end;
    }
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nothing_changed_is_one_run() {
        // What the original told about each bed of the starting base, over
        // and over: 446 bytes, all as they were.
        let state = vec![0u8; 446];
        assert_eq!(make(&state, &state), [0x00, 0xBE, 0x01, 0x00, 0x00]);
        assert_eq!(apply(&state, &[0x00, 0xBE, 0x01, 0x00, 0x00]), Some(state.clone()));
        // No state, nothing to tell; and nothing told changes nothing.
        assert_eq!(make(&[], &state), Vec::<u8>::new());
        assert_eq!(apply(&state, &[]), Some(state));
    }

    #[test]
    fn what_changed_is_told_and_no_more() {
        let before = [1u8, 2, 3, 4, 5, 6, 7, 8];
        let mut after = before;
        (after[2], after[3], after[7]) = (30, 40, 80);
        let delta = make(&before, &after);
        assert_eq!(
            delta,
            [&[0u8, 2, 0, 0, 0][..], &[1, 2, 0, 0, 0, 30, 40], &[0, 3, 0, 0, 0], &[1, 1, 0, 0, 0, 80]].concat()
        );
        assert_eq!(apply(&before, &delta), Some(after.to_vec()));
        // A change from the first byte on.
        assert_eq!(make(&[9, 9], &[1, 9]), [1, 1, 0, 0, 0, 1, 0, 1, 0, 0, 0]);
    }

    #[test]
    fn a_change_that_does_not_fit_is_refused() {
        let base = [0u8; 4];
        assert_eq!(apply(&base, &[0, 5, 0, 0, 0]), None, "a run beyond the end");
        assert_eq!(apply(&base, &[1, 2, 0, 0, 0, 7]), None, "bytes missing");
        assert_eq!(apply(&base, &[2, 1, 0, 0, 0]), None, "a kind that is none");
        // What is left over when fewer than five bytes remain is ignored.
        assert_eq!(apply(&base, &[1, 1, 0, 0, 0, 7, 0, 3]), Some(vec![7, 0, 0, 0]));
    }
}
