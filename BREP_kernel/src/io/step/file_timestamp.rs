//! Part 21 FILE_NAME requires an extended calendar date and time of day.
//! The JSON ABI allows the caller to omit the timestamp. Use the Unix
//! epoch in that case so identical inputs still have reproducible output.

const EPOCH: &str = "1970-01-01T00:00:00Z";

pub(super) fn for_header(input: &str) -> &str {
    if crate::switch!("BREP_STEP_FILE_TIMESTAMP", true) && !extended_datetime(input) {
        EPOCH
    } else {
        input
    }
}

fn number(field: &str) -> Option<u16> {
    field
        .bytes()
        .all(|c| c.is_ascii_digit())
        .then(|| field.parse().ok())
        .flatten()
}

fn extended_datetime(input: &str) -> bool {
    if !input.is_ascii() || input.len() < 19 {
        return false;
    }
    let (base, mut zone) = input.split_at(19);
    if &base[4..5] != "-"
        || &base[7..8] != "-"
        || &base[10..11] != "T"
        || &base[13..14] != ":"
        || &base[16..17] != ":"
    {
        return false;
    }
    let Some(year) = number(&base[..4]) else {
        return false;
    };
    let leap = year % 4 == 0 && (year % 100 != 0 || year % 400 == 0);
    let days = match number(&base[5..7]) {
        Some(2) if leap => 29,
        Some(2) => 28,
        Some(4 | 6 | 9 | 11) => 30,
        Some(1..=12) => 31,
        _ => return false,
    };
    if !matches!(number(&base[8..10]), Some(d) if (1..=days).contains(&d))
        || !matches!(number(&base[11..13]), Some(0..=23))
        || !matches!(number(&base[14..16]), Some(0..=59))
        || !matches!(number(&base[17..19]), Some(0..=59))
    {
        return false;
    }
    if let Some(rest) = zone.strip_prefix(['.', ',']) {
        zone = rest.trim_start_matches(|c: char| c.is_ascii_digit());
        if zone.len() == rest.len() {
            return false;
        }
    }
    match zone {
        "" | "Z" => true,
        _ => zone.strip_prefix(['+', '-']).is_some_and(|offset| {
            (offset.len() == 2
                || (offset.len() == 5
                    && offset.as_bytes()[2] == b':'
                    && matches!(number(&offset[3..]), Some(0..=59))))
                && matches!(number(&offset[..2]), Some(0..=23))
        }),
    }
}

