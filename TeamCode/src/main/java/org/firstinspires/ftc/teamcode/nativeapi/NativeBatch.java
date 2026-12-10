package org.firstinspires.ftc.teamcode.nativeapi;

import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Objects;

/** A dependency-free, versioned batch of UTF-8 key/value records. */
public final class NativeBatch {
    public static final int BATCH_ABI_VERSION = 1;

    private static final String HEADER = "biobuzz\t1\n";

    private final List<Entry> entries;

    private NativeBatch(List<Entry> entries) {
        this.entries = Collections.unmodifiableList(new ArrayList<>(entries));
    }

    /** Encodes this batch into a newly allocated byte array. */
    public byte[] encode() {
        return encodeEntries(this.entries);
    }

    /**
     * Parses a batch, rejecting malformed UTF-8, headers, records, and escapes.
     *
     * @throws IllegalArgumentException if the input is not a valid version 1 batch
     */
    public static NativeBatch parse(byte[] bytes) {
        Objects.requireNonNull(bytes, "bytes");
        String text = new String(bytes, StandardCharsets.UTF_8);
        // String decoding replaces malformed input. A round trip detects that replacement
        // while keeping this class limited to the JDK's standard charset support.
        if (!Arrays.equals(bytes, text.getBytes(StandardCharsets.UTF_8))) {
            throw new IllegalArgumentException("Invalid UTF-8 batch");
        }
        if (!text.startsWith(HEADER)) {
            throw new IllegalArgumentException("Invalid batch header or ABI version");
        }

        List<Entry> entries = new ArrayList<>();
        int offset = HEADER.length();
        while (offset < text.length()) {
            int newline = text.indexOf('\n', offset);
            if (newline < 0) {
                throw new IllegalArgumentException(
                        "Malformed batch: record is missing its terminating newline");
            }
            String line = text.substring(offset, newline);
            if (line.isEmpty()) {
                throw new IllegalArgumentException("Malformed batch: blank records are not allowed");
            }

            int tab = line.indexOf('\t');
            if (tab < 0) {
                throw new IllegalArgumentException("Malformed batch record: missing key/value tab");
            }
            if (tab != line.lastIndexOf('\t')) {
                throw new IllegalArgumentException("Malformed batch record: too many key/value tabs");
            }

            String key = unescape(line.substring(0, tab));
            String value = unescape(line.substring(tab + 1));
            entries.add(new Entry(key, value));
            offset = newline + 1;
        }
        return new NativeBatch(entries);
    }

    /** Returns the first value for {@code key}, or {@code null} when absent. */
    public String get(String key) {
        Objects.requireNonNull(key, "key");
        for (Entry entry : entries) {
            if (entry.key.equals(key)) {
                return entry.value;
            }
        }
        return null;
    }

    /** Returns an immutable list of all values for {@code key}, in wire order. */
    public List<String> getAll(String key) {
        Objects.requireNonNull(key, "key");
        List<String> values = new ArrayList<>();
        for (Entry entry : entries) {
            if (entry.key.equals(key)) {
                values.add(entry.value);
            }
        }
        if (values.isEmpty()) {
            return Collections.emptyList();
        }
        return Collections.unmodifiableList(values);
    }

    public boolean getBoolean(String key) {
        return parseBoolean(key, require(key));
    }

    public boolean getBoolean(String key, boolean defaultValue) {
        String value = get(key);
        return value == null ? defaultValue : parseBoolean(key, value);
    }

    public int getInt(String key) {
        return Integer.parseInt(require(key));
    }

    public int getInt(String key, int defaultValue) {
        String value = get(key);
        return value == null ? defaultValue : Integer.parseInt(value);
    }

    public long getLong(String key) {
        return Long.parseLong(require(key));
    }

    public long getLong(String key, long defaultValue) {
        String value = get(key);
        return value == null ? defaultValue : Long.parseLong(value);
    }

    public double getDouble(String key) {
        return parseDouble(key, require(key));
    }

    public double getDouble(String key, double defaultValue) {
        String value = get(key);
        return value == null ? defaultValue : parseDouble(key, value);
    }

    private String require(String key) {
        String value = get(key);
        if (value == null) {
            throw new IllegalArgumentException("Missing required batch key: " + key);
        }
        return value;
    }

    private static boolean parseBoolean(String key, String value) {
        if (value.equals("true")) {
            return true;
        }
        if (value.equals("false")) {
            return false;
        }
        throw new IllegalArgumentException(
                "Invalid boolean for key " + key + ": expected true or false, got " + value);
    }

    private static double parseDouble(String key, String value) {
        double parsed = Double.parseDouble(value);
        if (!Double.isFinite(parsed)) {
            throw new IllegalArgumentException(
                    "Invalid double for key " + key + ": value is not finite");
        }
        return parsed;
    }

    private static byte[] encodeEntries(List<Entry> entries) {
        StringBuilder encoded = new StringBuilder(HEADER);
        for (Entry entry : entries) {
            escapeInto(entry.key, encoded);
            encoded.append('\t');
            escapeInto(entry.value, encoded);
            encoded.append('\n');
        }
        return encoded.toString().getBytes(StandardCharsets.UTF_8);
    }

    private static void escapeInto(String text, StringBuilder output) {
        for (int index = 0; index < text.length(); index++) {
            char character = text.charAt(index);
            switch (character) {
                case '\\':
                    output.append("\\\\");
                    break;
                case '\n':
                    output.append("\\n");
                    break;
                case '\r':
                    output.append("\\r");
                    break;
                case '\t':
                    output.append("\\t");
                    break;
                default:
                    output.append(character);
                    break;
            }
        }
    }

    private static String unescape(String text) {
        StringBuilder decoded = new StringBuilder(text.length());
        int index = 0;
        while (index < text.length()) {
            char character = text.charAt(index++);
            if (character == '\r') {
                throw new IllegalArgumentException(
                        "Malformed record: unescaped carriage return");
            }
            if (character != '\\') {
                decoded.append(character);
                continue;
            }
            if (index == text.length()) {
                throw new IllegalArgumentException("Malformed escape: trailing backslash");
            }
            char escape = text.charAt(index++);
            switch (escape) {
                case '\\':
                    decoded.append('\\');
                    break;
                case 'n':
                    decoded.append('\n');
                    break;
                case 'r':
                    decoded.append('\r');
                    break;
                case 't':
                    decoded.append('\t');
                    break;
                default:
                    throw new IllegalArgumentException(
                            "Malformed escape: unknown sequence \\" + escape);
            }
        }
        return decoded.toString();
    }

    private static String requireValidText(String text, String field) {
        Objects.requireNonNull(text, field);
        for (int index = 0; index < text.length(); index++) {
            char character = text.charAt(index);
            if (Character.isHighSurrogate(character)) {
                if (index + 1 >= text.length()
                        || !Character.isLowSurrogate(text.charAt(index + 1))) {
                    throw new IllegalArgumentException(field + " contains an unpaired surrogate");
                }
                index++;
            } else if (Character.isLowSurrogate(character)) {
                throw new IllegalArgumentException(field + " contains an unpaired surrogate");
            }
        }
        return text;
    }

    private static final class Entry {
        private final String key;
        private final String value;

        private Entry(String key, String value) {
            this.key = key;
            this.value = value;
        }
    }

    /** Mutable builder for a version 1 batch. */
    public static final class Builder {
        private final List<Entry> entries = new ArrayList<>();

        public Builder add(String key, String value) {
            entries.add(new Entry(requireValidText(key, "key"), requireValidText(value, "value")));
            return this;
        }

        public Builder add(String key, boolean value) {
            return add(key, Boolean.toString(value));
        }

        public Builder add(String key, int value) {
            return add(key, Integer.toString(value));
        }

        public Builder add(String key, long value) {
            return add(key, Long.toString(value));
        }

        public Builder add(String key, double value) {
            if (!Double.isFinite(value)) {
                throw new IllegalArgumentException("Non-finite double for key " + key);
            }
            return add(key, Double.toString(value));
        }

        public byte[] encode() {
            return encodeEntries(entries);
        }
    }
}
