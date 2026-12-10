//! Java-style telemetry formatting with non-throwing diagnostics.
//!
//! The formatter covers the conversions used by BioBuzz (`s`, `d`, `f`, `%`,
//! and `n`), including width, precision, sign, zero-padding, and left alignment.
//! Invalid input never escapes as an exception: the returned string contains
//! the original format, arguments, and Java-compatible error classification.

use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::{PoisonError, RwLock};

#[derive(Debug, Clone, PartialEq)]
pub enum FormatArg {
    Null,
    Bool(bool),
    Integer(i128),
    Float(f64),
    String(String),
    Char(char),
}

impl FormatArg {
    fn java_string(&self) -> String {
        match self {
            Self::Null => "null".to_owned(),
            Self::Bool(value) => value.to_string(),
            Self::Integer(value) => value.to_string(),
            Self::Float(value) => java_double_to_string(*value),
            Self::String(value) => value.clone(),
            Self::Char(value) => value.to_string(),
        }
    }

    fn java_class(&self) -> &'static str {
        match self {
            Self::Null => "null",
            Self::Bool(_) => "java.lang.Boolean",
            Self::Integer(_) => "java.lang.Long",
            Self::Float(_) => "java.lang.Double",
            Self::String(_) => "java.lang.String",
            Self::Char(_) => "java.lang.Character",
        }
    }
}

impl From<&str> for FormatArg {
    fn from(value: &str) -> Self {
        Self::String(value.to_owned())
    }
}

impl From<String> for FormatArg {
    fn from(value: String) -> Self {
        Self::String(value)
    }
}

impl From<&String> for FormatArg {
    fn from(value: &String) -> Self {
        Self::String(value.clone())
    }
}

impl From<bool> for FormatArg {
    fn from(value: bool) -> Self {
        Self::Bool(value)
    }
}

impl From<char> for FormatArg {
    fn from(value: char) -> Self {
        Self::Char(value)
    }
}

impl From<f64> for FormatArg {
    fn from(value: f64) -> Self {
        Self::Float(value)
    }
}

impl From<f32> for FormatArg {
    fn from(value: f32) -> Self {
        Self::Float(value as f64)
    }
}

macro_rules! integer_arguments {
    ($($kind:ty),* $(,)?) => {
        $(
            impl From<$kind> for FormatArg {
                fn from(value: $kind) -> Self {
                    Self::Integer(value as i128)
                }
            }
        )*
    };
}

integer_arguments!(i8, i16, i32, i64, i128, isize, u8, u16, u32, u64, usize);

impl<T: Into<FormatArg>> From<Option<T>> for FormatArg {
    fn from(value: Option<T>) -> Self {
        value.map(Into::into).unwrap_or(Self::Null)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FormatLocale {
    Default,
    Us,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FormatErrorEvent {
    pub format: String,
    pub arguments: String,
    pub error: String,
}

pub type FormatErrorListener = fn(&FormatErrorEvent);

static FORMAT_ERROR_LISTENER: RwLock<Option<FormatErrorListener>> = RwLock::new(None);

/// Installs the BlackBox bridge. Listener panics are contained just as the
/// Kotlin `runCatching` contains BlackBox failures.
pub fn set_format_error_listener(listener: Option<FormatErrorListener>) {
    *FORMAT_ERROR_LISTENER
        .write()
        .unwrap_or_else(PoisonError::into_inner) = listener;
}

pub fn safe_format(format: &str, args: &[FormatArg]) -> String {
    safe_format_with_locale(None, format, args)
}

pub fn safe_format_with_locale(
    _locale: Option<FormatLocale>,
    format: &str,
    args: &[FormatArg],
) -> String {
    match java_format(format, args) {
        Ok(formatted) => formatted,
        Err(error) => {
            let arguments = format!(
                "[{}]",
                args.iter()
                    .map(FormatArg::java_string)
                    .collect::<Vec<_>>()
                    .join(", ")
            );
            let event = FormatErrorEvent {
                format: format.to_owned(),
                arguments: arguments.clone(),
                error: format!("java.util.{}: {}", error.class_name, error.message),
            };
            let listener = *FORMAT_ERROR_LISTENER
                .read()
                .unwrap_or_else(PoisonError::into_inner);
            if let Some(listener) = listener {
                let _ = catch_unwind(AssertUnwindSafe(|| listener(&event)));
            }
            format!(
                "{} | args={} | {}: {}",
                format, arguments, error.class_name, error.message
            )
        }
    }
}

/// Extension equivalent of Kotlin's `String.fmt(vararg args)`.
pub trait SafeFormatExt {
    fn fmt(&self, args: &[FormatArg]) -> String;
}

impl SafeFormatExt for str {
    fn fmt(&self, args: &[FormatArg]) -> String {
        safe_format(self, args)
    }
}

#[derive(Debug)]
struct FormatError {
    class_name: &'static str,
    message: String,
}

impl FormatError {
    fn unknown(conversion: char) -> Self {
        Self {
            class_name: "UnknownFormatConversionException",
            message: format!("Conversion = '{conversion}'"),
        }
    }

    fn missing(specifier: &str) -> Self {
        Self {
            class_name: "MissingFormatArgumentException",
            message: format!("Format specifier '{specifier}'"),
        }
    }

    fn conversion(conversion: char, argument: &FormatArg) -> Self {
        Self {
            class_name: "IllegalFormatConversionException",
            message: format!("{conversion} != {}", argument.java_class()),
        }
    }

    fn precision() -> Self {
        Self {
            class_name: "IllegalFormatPrecisionException",
            message: "invalid precision".to_owned(),
        }
    }

    fn flags(message: impl Into<String>) -> Self {
        Self {
            class_name: "IllegalFormatFlagsException",
            message: message.into(),
        }
    }
}

#[derive(Default)]
struct Specifier {
    left: bool,
    plus: bool,
    space: bool,
    zero: bool,
    alternate: bool,
    grouping: bool,
    parentheses: bool,
    width: Option<usize>,
    precision: Option<usize>,
    conversion: char,
}

fn java_format(format: &str, args: &[FormatArg]) -> Result<String, FormatError> {
    let mut output = String::with_capacity(format.len());
    let mut rest = format;
    let mut next_argument = 0usize;

    while let Some(percent) = rest.find('%') {
        output.push_str(&rest[..percent]);
        let after_percent = &rest[percent + 1..];
        let (specifier, specifier_len) = parse_specifier(after_percent)?;
        let raw_specifier = &rest[..percent + 1 + specifier_len];
        rest = &after_percent[specifier_len..];

        match specifier.conversion {
            '%' => {
                if specifier.precision.is_some() {
                    return Err(FormatError::precision());
                }
                output.push_str(&pad_text("%".to_owned(), &specifier)?);
            }
            'n' => {
                if specifier.width.is_some() || specifier.precision.is_some() {
                    return Err(FormatError::flags("width or precision with line separator"));
                }
                output.push('\n');
            }
            _ => {
                let Some(argument) = args.get(next_argument) else {
                    return Err(FormatError::missing(raw_specifier));
                };
                next_argument += 1;
                let rendered = match specifier.conversion {
                    's' | 'S' => {
                        let mut text = argument.java_string();
                        if let Some(precision) = specifier.precision {
                            text = text.chars().take(precision).collect();
                        }
                        if specifier.conversion == 'S' {
                            text = text.to_uppercase();
                        }
                        pad_text(text, &specifier)?
                    }
                    'd' => match argument {
                        FormatArg::Integer(value) => format_integer(*value, &specifier)?,
                        _ => return Err(FormatError::conversion('d', argument)),
                    },
                    'f' => match argument {
                        FormatArg::Float(value) => format_float(*value, &specifier)?,
                        _ => return Err(FormatError::conversion('f', argument)),
                    },
                    conversion => return Err(FormatError::unknown(conversion)),
                };
                output.push_str(&rendered);
            }
        }
    }
    output.push_str(rest);
    Ok(output)
}

/// Parses everything after `%`, returning the specifier and its UTF-8 length.
fn parse_specifier(input: &str) -> Result<(Specifier, usize), FormatError> {
    let mut specifier = Specifier::default();
    let mut chars = input.char_indices().peekable();
    let mut end = 0;

    loop {
        let Some((index, character)) = chars.peek().copied() else {
            return Err(FormatError::unknown('\u{ffff}'));
        };
        let is_flag = matches!(character, '-' | '+' | ' ' | '0' | '#' | ',' | '(');
        if !is_flag {
            break;
        }
        chars.next();
        end = index + character.len_utf8();
        let flag = match character {
            '-' => &mut specifier.left,
            '+' => &mut specifier.plus,
            ' ' => &mut specifier.space,
            '0' => &mut specifier.zero,
            '#' => &mut specifier.alternate,
            ',' => &mut specifier.grouping,
            '(' => &mut specifier.parentheses,
            _ => unreachable!(),
        };
        if *flag {
            return Err(FormatError::flags(format!("Flags = '{character}'")));
        }
        *flag = true;
    }

    let width_start = end;
    while let Some((index, character)) = chars.peek().copied() {
        if !character.is_ascii_digit() {
            break;
        }
        chars.next();
        end = index + character.len_utf8();
    }
    if end > width_start {
        specifier.width = input[width_start..end].parse::<usize>().ok();
        if specifier.width.is_none() {
            return Err(FormatError::flags("invalid width"));
        }
    }

    if let Some((_, '.')) = chars.peek().copied() {
        chars.next();
        end += 1;
        let precision_start = end;
        while let Some((index, character)) = chars.peek().copied() {
            if !character.is_ascii_digit() {
                break;
            }
            chars.next();
            end = index + character.len_utf8();
        }
        if end == precision_start {
            return Err(FormatError::precision());
        }
        specifier.precision = input[precision_start..end].parse::<usize>().ok();
        if specifier.precision.is_none() {
            return Err(FormatError::precision());
        }
    }

    let Some((index, conversion)) = chars.next() else {
        return Err(FormatError::unknown('\u{ffff}'));
    };
    end = index + conversion.len_utf8();
    specifier.conversion = conversion;
    Ok((specifier, end))
}

fn pad_text(text: String, specifier: &Specifier) -> Result<String, FormatError> {
    if specifier.zero
        || specifier.plus
        || specifier.space
        || specifier.alternate
        || specifier.grouping
        || specifier.parentheses
    {
        return Err(FormatError::flags("invalid flags for text conversion"));
    }
    Ok(apply_width(text, specifier.width, specifier.left))
}

fn apply_width(text: String, width: Option<usize>, left: bool) -> String {
    let Some(width) = width else {
        return text;
    };
    let length = text.chars().count();
    if length >= width {
        return text;
    }
    let padding = " ".repeat(width - length);
    if left {
        format!("{text}{padding}")
    } else {
        format!("{padding}{text}")
    }
}

fn format_integer(value: i128, specifier: &Specifier) -> Result<String, FormatError> {
    if specifier.precision.is_some() {
        return Err(FormatError::precision());
    }
    if specifier.alternate {
        return Err(FormatError::flags("Flags = '#'"));
    }
    Ok(finish_number(
        value.unsigned_abs().to_string(),
        value < 0,
        specifier,
    ))
}

fn format_float(value: f64, specifier: &Specifier) -> Result<String, FormatError> {
    let precision = specifier.precision.unwrap_or(6);
    let negative = value.is_sign_negative() && !value.is_nan();
    let mut body = if value.is_nan() {
        "NaN".to_owned()
    } else if value == f64::INFINITY {
        "Infinity".to_owned()
    } else {
        format_fixed_half_up(value.abs(), precision)
    };
    if specifier.alternate && precision == 0 && body != "NaN" && body != "Infinity" {
        body.push('.');
    }
    Ok(finish_number(body, negative, specifier))
}

fn finish_number(mut digits: String, negative: bool, specifier: &Specifier) -> String {
    let is_nan = digits == "NaN";
    let is_infinite = digits == "Infinity";
    if specifier.grouping && !is_nan && !is_infinite {
        let (integer, fraction) = match digits.find('.') {
            Some(dot) => (digits[..dot].to_owned(), digits[dot..].to_owned()),
            None => (digits, String::new()),
        };
        digits = group_decimal(integer);
        digits.push_str(&fraction);
    }

    let (prefix, suffix) = if is_nan {
        (String::new(), String::new())
    } else if negative && specifier.parentheses {
        ("(".to_owned(), ")".to_owned())
    } else if negative {
        ("-".to_owned(), String::new())
    } else if specifier.plus {
        ("+".to_owned(), String::new())
    } else if specifier.space {
        (" ".to_owned(), String::new())
    } else {
        (String::new(), String::new())
    };

    let plain_length = prefix.chars().count() + digits.chars().count() + suffix.chars().count();
    if specifier.zero && !specifier.left && !is_nan && !is_infinite {
        if let Some(width) = specifier.width {
            if plain_length < width && suffix.is_empty() {
                digits.insert_str(0, &"0".repeat(width - plain_length));
            }
        }
    }
    apply_width(
        format!("{prefix}{digits}{suffix}"),
        specifier.width,
        specifier.left,
    )
}

fn group_decimal(digits: String) -> String {
    let mut grouped = String::with_capacity(digits.len() + digits.len() / 3);
    for (index, character) in digits.chars().enumerate() {
        if index > 0 && (digits.len() - index) % 3 == 0 {
            grouped.push(',');
        }
        grouped.push(character);
    }
    grouped
}

/// Java Formatter uses half-up decimal rounding rather than Rust's ties-even.
fn format_fixed_half_up(value: f64, digits: usize) -> String {
    let factor = 10_f64.powi(digits.min(i32::MAX as usize) as i32);
    let scaled = value * factor;
    let rounded = if scaled.is_finite() {
        (scaled + 0.5).floor() / factor
    } else {
        value
    };
    format!("{rounded:.digits$}")
}

fn java_double_to_string(value: f64) -> String {
    if value.is_nan() {
        return "NaN".to_owned();
    }
    if value == f64::INFINITY {
        return "Infinity".to_owned();
    }
    if value == f64::NEG_INFINITY {
        return "-Infinity".to_owned();
    }
    if value == 0.0 {
        return if value.is_sign_negative() {
            "-0.0".to_owned()
        } else {
            "0.0".to_owned()
        };
    }
    let absolute = value.abs();
    let mut text = if !(1e-3..1e7).contains(&absolute) {
        let scientific = format!("{value:e}");
        let Some((mantissa, exponent)) = scientific.split_once('e') else {
            return scientific;
        };
        let mantissa = if mantissa.contains('.') {
            mantissa.to_owned()
        } else {
            format!("{mantissa}.0")
        };
        return format!("{mantissa}E{exponent}");
    } else {
        value.to_string()
    };
    if !text.contains('.') {
        text.push_str(".0");
    }
    text
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn valid_formatting_is_unchanged() {
        assert_eq!(
            safe_format("%s | J %.0f N %s", &["50%".into(), 12.0.into(), 7.0.into()]),
            "50% | J 12 N 7.0"
        );
        assert_eq!(
            safe_format_with_locale(Some(FormatLocale::Us), "%.2f", &[1.25.into()]),
            "1.25"
        );
        assert_eq!(safe_format("%.0f%%", &[50.0.into()]), "50%");
        assert_eq!("%.0f%%".fmt(&[50.0.into()]), "50%");
    }

    #[test]
    fn illegal_conversion_returns_the_exact_culprit_instead_of_throwing() {
        let result = safe_format("bad %|", &[42.into()]);
        assert!(result.contains("bad %|"));
        assert!(result.contains("42"));
        assert!(result.contains("UnknownFormatConversionException"));
        assert!(result.contains("Conversion = '|'"));
    }

    #[test]
    fn wrong_argument_type_also_falls_back_with_diagnostic_data() {
        let result = safe_format("value %.0f", &["not a number".into()]);
        assert!(result.contains("value %.0f"));
        assert!(result.contains("not a number"));
        assert!(result.contains("IllegalFormatConversionException"));
    }

    #[test]
    fn production_width_sign_and_zero_padding_are_supported() {
        assert_eq!(
            safe_format("frame_%06d.jpg", &[12.into()]),
            "frame_000012.jpg"
        );
        assert_eq!(safe_format("%+.1f", &[12.0.into()]), "+12.0");
        assert_eq!(safe_format("%06d", &[(-12_i64).into()]), "-00012");
        assert_eq!(safe_format("%-4s!", &["x".into()]), "x   !");
    }

    #[test]
    fn floating_point_uses_java_half_up_rounding() {
        assert_eq!(safe_format("%.0f", &[2.5.into()]), "3");
        assert_eq!(safe_format("%.2f", &[2.675.into()]), "2.68");
        assert_eq!(safe_format("%.1f", &[(-2.25_f64).into()]), "-2.3");
    }

    #[test]
    fn missing_arguments_and_trailing_percent_are_contained() {
        assert!(
            safe_format("%s %d", &["only one".into()]).contains("MissingFormatArgumentException")
        );
        assert!(safe_format("trailing %", &[]).contains("UnknownFormatConversionException"));
    }

    #[test]
    fn non_finite_and_null_values_match_java_spellings() {
        assert_eq!(
            safe_format("%s %s", &[f64::NAN.into(), f64::INFINITY.into()]),
            "NaN Infinity"
        );
        assert_eq!(
            safe_format("%s %.0f", &[FormatArg::Null, 12.0.into()]),
            "null 12"
        );
        assert_eq!(safe_format("%+08.1f", &[f64::NAN.into()]), "     NaN");
        assert_eq!(safe_format("%+f", &[f64::INFINITY.into()]), "+Infinity");
        assert_eq!(FormatArg::from(12.0).java_string(), "12.0");
        assert_eq!(FormatArg::from(1e7).java_string(), "1.0E7");
    }
}
