use std::str;

pub const BATCH_ABI_VERSION: u32 = 1;

const HEADER: &str = "biobuzz\t1\n";

/// An owned collection of decoded batch records.
///
/// Records retain their wire order. When a key is repeated, [`Batch::get`]
/// returns its first value and [`Batch::get_all`] returns every value in order.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Batch {
    records: Vec<(String, String)>,
}

impl Batch {
    pub fn parse(bytes: &[u8]) -> Result<Self, String> {
        let text = str::from_utf8(bytes).map_err(|error| format!("invalid UTF-8: {error}"))?;
        let mut remaining = text
            .strip_prefix(HEADER)
            .ok_or_else(|| "invalid batch header or ABI version".to_string())?;
        let mut records = Vec::new();

        while !remaining.is_empty() {
            let newline = remaining.find('\n').ok_or_else(|| {
                "malformed batch: record is missing its terminating newline".to_string()
            })?;
            let line = &remaining[..newline];
            if line.is_empty() {
                return Err("malformed batch: blank records are not allowed".to_string());
            }

            let (encoded_key, encoded_value) = line
                .split_once('\t')
                .ok_or_else(|| "malformed batch record: missing key/value tab".to_string())?;
            if encoded_value.contains('\t') {
                return Err("malformed batch record: too many key/value tabs".to_string());
            }

            let key = unescape(encoded_key)?;
            let value = unescape(encoded_value)?;
            records.push((key, value));
            remaining = &remaining[newline + 1..];
        }

        Ok(Self { records })
    }

    /// Returns every decoded record in its original wire order.
    pub fn records(&self) -> &[(String, String)] {
        &self.records
    }

    /// Returns the first value for `key`, or `None` when the key is absent.
    pub fn get(&self, key: &str) -> Option<&str> {
        self.records
            .iter()
            .find(|(record_key, _)| record_key == key)
            .map(|(_, value)| value.as_str())
    }

    /// Returns all values for `key` in their original wire order.
    pub fn get_all(&self, key: &str) -> Vec<&str> {
        self.records
            .iter()
            .filter(|(record_key, _)| record_key == key)
            .map(|(_, value)| value.as_str())
            .collect()
    }

    /// Gets an optional boolean. Only the exact strings `true` and `false` are valid.
    pub fn get_bool(&self, key: &str) -> Result<Option<bool>, String> {
        match self.get(key) {
            None => Ok(None),
            Some("true") => Ok(Some(true)),
            Some("false") => Ok(Some(false)),
            Some(value) => Err(format!(
                "invalid boolean for key {key:?}: expected true or false, got {value:?}"
            )),
        }
    }

    /// Gets an optional signed 64-bit integer.
    pub fn get_i64(&self, key: &str) -> Result<Option<i64>, String> {
        self.get(key)
            .map(|value| {
                value
                    .parse::<i64>()
                    .map_err(|error| format!("invalid i64 for key {key:?} ({value:?}): {error}"))
            })
            .transpose()
    }

    /// Gets an optional finite double-precision floating-point number.
    pub fn get_f64(&self, key: &str) -> Result<Option<f64>, String> {
        self.get(key)
            .map(|value| {
                let parsed = value
                    .parse::<f64>()
                    .map_err(|error| format!("invalid f64 for key {key:?} ({value:?}): {error}"))?;
                if !parsed.is_finite() {
                    return Err(format!(
                        "invalid f64 for key {key:?}: {value:?} is not finite"
                    ));
                }
                Ok(parsed)
            })
            .transpose()
    }
}

/// Encodes records in the versioned batch wire format.
#[derive(Clone, Debug)]
pub struct BatchBuilder {
    encoded: Vec<u8>,
}

impl BatchBuilder {
    pub fn new() -> Self {
        Self {
            encoded: HEADER.as_bytes().to_vec(),
        }
    }

    pub fn add(&mut self, key: &str, value: &str) -> &mut Self {
        escape_into(key, &mut self.encoded);
        self.encoded.push(b'\t');
        escape_into(value, &mut self.encoded);
        self.encoded.push(b'\n');
        self
    }

    pub fn add_bool(&mut self, key: &str, value: bool) -> &mut Self {
        self.add(key, if value { "true" } else { "false" })
    }

    pub fn add_i64(&mut self, key: &str, value: i64) -> &mut Self {
        self.add(key, &value.to_string())
    }

    /// Adds a finite floating-point value without modifying the builder on error.
    pub fn add_f64(&mut self, key: &str, value: f64) -> Result<&mut Self, String> {
        if !value.is_finite() {
            return Err(format!("non-finite f64 for key {key:?}"));
        }
        Ok(self.add(key, &value.to_string()))
    }

    pub fn finish(self) -> Vec<u8> {
        self.encoded
    }
}

impl Default for BatchBuilder {
    fn default() -> Self {
        Self::new()
    }
}

fn escape_into(text: &str, output: &mut Vec<u8>) {
    for character in text.chars() {
        match character {
            '\\' => output.extend_from_slice(b"\\\\"),
            '\n' => output.extend_from_slice(b"\\n"),
            '\r' => output.extend_from_slice(b"\\r"),
            '\t' => output.extend_from_slice(b"\\t"),
            _ => {
                let mut encoded = [0; 4];
                output.extend_from_slice(character.encode_utf8(&mut encoded).as_bytes());
            }
        }
    }
}

fn unescape(text: &str) -> Result<String, String> {
    let mut decoded = String::with_capacity(text.len());
    let mut characters = text.chars();

    while let Some(character) = characters.next() {
        match character {
            '\\' => match characters.next() {
                Some('\\') => decoded.push('\\'),
                Some('n') => decoded.push('\n'),
                Some('r') => decoded.push('\r'),
                Some('t') => decoded.push('\t'),
                Some(escape) => {
                    return Err(format!("malformed escape: unknown sequence \\{escape}"));
                }
                None => return Err("malformed escape: trailing backslash".to_string()),
            },
            '\r' => {
                return Err("malformed record: unescaped carriage return".to_string());
            }
            _ => decoded.push(character),
        }
    }

    Ok(decoded)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn exact_header_and_empty_batch() {
        let encoded = BatchBuilder::new().finish();
        assert_eq!(encoded, b"biobuzz\t1\n");
        let batch = Batch::parse(&encoded).unwrap();
        assert_eq!(batch.get("missing"), None);
        assert!(batch.get_all("missing").is_empty());
    }

    #[test]
    fn escapes_round_trip_in_keys_and_values() {
        let key = "key\\part\nnext\rreturn\ttab";
        let value = "value\\part\nnext\rreturn\ttab";
        let mut builder = BatchBuilder::new();
        builder
            .add(key, value)
            .add("empty", "")
            .add("literal", "\\n\\r\\t\\\\");

        let encoded = builder.finish();
        assert_eq!(
            encoded,
            b"biobuzz\t1\nkey\\\\part\\nnext\\rreturn\\ttab\tvalue\\\\part\\nnext\\rreturn\\ttab\nempty\t\nliteral\t\\\\n\\\\r\\\\t\\\\\\\\\n"
        );

        let batch = Batch::parse(&encoded).unwrap();
        assert_eq!(batch.get(key), Some(value));
        assert_eq!(batch.get("empty"), Some(""));
        assert_eq!(batch.get("literal"), Some("\\n\\r\\t\\\\"));
    }

    #[test]
    fn unicode_round_trip() {
        let mut builder = BatchBuilder::new();
        builder.add("球🤖", " café Ελληνικά 中文 ");
        let encoded = builder.finish();
        let batch = Batch::parse(&encoded).unwrap();
        assert_eq!(batch.get("球🤖"), Some(" café Ελληνικά 中文 "));
        assert_eq!(
            encoded,
            "biobuzz\t1\n球🤖\t café Ελληνικά 中文 \n".as_bytes()
        );
    }

    #[test]
    fn repeated_records_preserve_order() {
        let mut builder = BatchBuilder::new();
        builder.add("item", "first").add("other", "x");
        builder.add("item", "second").add("item", "third");
        let batch = Batch::parse(&builder.finish()).unwrap();
        assert_eq!(batch.get("item"), Some("first"));
        assert_eq!(batch.get_all("item"), vec!["first", "second", "third"]);
    }

    #[test]
    fn typed_values_and_missing_are_distinct_from_malformed() {
        let mut builder = BatchBuilder::new();
        builder.add_bool("bool", true).add_i64("int", i64::MIN);
        builder.add_f64("float", -12.5).unwrap();
        let batch = Batch::parse(&builder.finish()).unwrap();
        assert_eq!(batch.get_bool("bool"), Ok(Some(true)));
        assert_eq!(batch.get_i64("int"), Ok(Some(i64::MIN)));
        assert_eq!(batch.get_f64("float"), Ok(Some(-12.5)));
        assert_eq!(batch.get_bool("missing"), Ok(None));
        assert_eq!(batch.get_i64("missing"), Ok(None));
        assert_eq!(batch.get_f64("missing"), Ok(None));

        for invalid in ["True", "1", "yes", ""] {
            let mut builder = BatchBuilder::new();
            builder.add("bool", invalid);
            assert!(
                Batch::parse(&builder.finish())
                    .unwrap()
                    .get_bool("bool")
                    .is_err()
            );
        }
        assert!(
            Batch::parse(b"biobuzz\t1\nint\t9223372036854775808\n")
                .unwrap()
                .get_i64("int")
                .is_err()
        );
        assert!(
            Batch::parse(b"biobuzz\t1\nfloat\t1.2.3\n")
                .unwrap()
                .get_f64("float")
                .is_err()
        );
    }

    #[test]
    fn nonfinite_floats_are_rejected() {
        for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let mut builder = BatchBuilder::new();
            assert!(builder.add_f64("float", value).is_err());
            assert_eq!(builder.finish(), HEADER.as_bytes());
        }

        for value in ["NaN", "inf", "-inf"] {
            let mut builder = BatchBuilder::new();
            builder.add("float", value);
            assert!(
                Batch::parse(&builder.finish())
                    .unwrap()
                    .get_f64("float")
                    .is_err()
            );
        }
    }

    #[test]
    fn malformed_inputs_are_rejected() {
        let malformed: &[&[u8]] = &[
            b"",
            b"biobuzz\t1",
            b"biobuzz\t0\n",
            b"biobuzz\t2\n",
            b"biobuzz\t10\n",
            b"biobuzz\t1\r\n",
            b"biobuzz\t1\nkey\tvalue",
            b"biobuzz\t1\n\n",
            b"biobuzz\t1\nkey\tvalue\n\n",
            b"biobuzz\t1\n# comment\n",
            b"biobuzz\t1\nkey\n",
            b"biobuzz\t1\nkey\tvalue\textra\n",
            b"biobuzz\t1\nkey\\q\tvalue\n",
            b"biobuzz\t1\nkey\\\tvalue\n",
            b"biobuzz\t1\nkey\tvalue\\q\n",
            b"biobuzz\t1\nkey\tvalue\\\n",
            b"biobuzz\t1\nkey\r\tvalue\n",
            b"biobuzz\t1\nkey\tvalue\r\n",
        ];
        for input in malformed {
            assert!(
                Batch::parse(input).is_err(),
                "accepted malformed input {input:?}"
            );
        }

        assert!(Batch::parse(&[0xff, 0xfe]).is_err());
        assert!(Batch::parse(b"biobuzz\t1\nkey\t\xff\n").is_err());
    }

    #[test]
    fn escaped_empty_keys_are_unambiguous() {
        let mut builder = BatchBuilder::new();
        builder.add("", "value").add("\t", "tab-key");
        let batch = Batch::parse(&builder.finish()).unwrap();
        assert_eq!(batch.get(""), Some("value"));
        assert_eq!(batch.get("\t"), Some("tab-key"));
    }
}
