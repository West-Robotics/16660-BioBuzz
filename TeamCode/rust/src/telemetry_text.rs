//! Telemetry helpers that keep literal text separate from format strings.

use crate::safe_format::FormatArg;

/// The two SDK `addData` overloads remain deliberately distinct. A JNI adapter
/// maps `add_data_object` to `addData(String, Object)` and
/// `add_data_formatted` to `addData(String, String, Object...)`.
pub trait Telemetry {
    fn add_data_object(&mut self, caption: &str, value: FormatArg);
    fn add_data_formatted(&mut self, caption: &str, format: &str, args: &[FormatArg]);
}

/// Adds a value literally. In particular, percent signs in strings are never
/// interpreted again during telemetry composition.
pub fn add_text<T: Into<FormatArg>>(telemetry: &mut dyn Telemetry, caption: &str, value: T) {
    let value = match value.into() {
        FormatArg::Null => FormatArg::from("null"),
        value => value,
    };
    telemetry.add_data_object(caption, value);
}

/// Adds an intentional native format call without eagerly rendering its args.
pub fn add_formatted(
    telemetry: &mut dyn Telemetry,
    caption: &str,
    format: &str,
    args: &[FormatArg],
) {
    telemetry.add_data_formatted(caption, format, args);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Debug, Clone, PartialEq)]
    enum Call {
        Object(String, FormatArg),
        Formatted(String, String, Vec<FormatArg>),
    }

    #[derive(Default)]
    struct RecordingTelemetry {
        calls: Vec<Call>,
    }

    impl Telemetry for RecordingTelemetry {
        fn add_data_object(&mut self, caption: &str, value: FormatArg) {
            self.calls.push(Call::Object(caption.to_owned(), value));
        }

        fn add_data_formatted(&mut self, caption: &str, format: &str, args: &[FormatArg]) {
            self.calls.push(Call::Formatted(
                caption.to_owned(),
                format.to_owned(),
                args.to_vec(),
            ));
        }
    }

    #[test]
    fn formatted_strings_use_object_overload_and_stay_literal() {
        let mut telemetry = RecordingTelemetry::default();
        let value = "50% | J 12 N 7.0";
        add_text(&mut telemetry, "CPU / heap MB", value);
        assert_eq!(
            telemetry.calls,
            vec![Call::Object(
                "CPU / heap MB".to_owned(),
                FormatArg::from(value)
            )]
        );
    }

    #[test]
    fn intentional_formatted_calls_preserve_native_format_arguments() {
        let mut telemetry = RecordingTelemetry::default();
        add_formatted(&mut telemetry, "distance", "%.0f cm", &[12.0.into()]);
        assert_eq!(
            telemetry.calls,
            vec![Call::Formatted(
                "distance".to_owned(),
                "%.0f cm".to_owned(),
                vec![12.0.into()]
            )]
        );
    }

    #[test]
    fn numeric_and_null_values_also_use_object_overload() {
        let mut telemetry = RecordingTelemetry::default();
        add_text(&mut telemetry, "answer", 42);
        add_text(&mut telemetry, "missing", FormatArg::Null);
        assert_eq!(
            telemetry.calls,
            vec![
                Call::Object("answer".to_owned(), FormatArg::Integer(42)),
                Call::Object("missing".to_owned(), FormatArg::from("null")),
            ]
        );
    }
}
