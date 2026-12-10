package org.firstinspires.ftc.teamcode.nativeapi;

/** Minimal Java entry point for the versioned native engine interface. */
public final class BioBuzzNative {
    public static final int ABI_VERSION = 1;

    static {
        System.loadLibrary("biobuzz");
    }

    private BioBuzzNative() {
    }

    public static int abiVersion() {
        return nativeAbiVersion();
    }

    /** Creates an engine using its exact legacy OpMode display name. */
    public static long create(String opModeDisplayName) {
        return nativeCreate(opModeDisplayName);
    }

    /** Exchanges one opaque, versioned batch of engine bytes. */
    public static byte[] update(long handle, byte[] input) {
        return nativeUpdate(handle, input);
    }

    /** Sends one RGBA camera frame without a per-pixel JNI crossing. */
    public static void frame(
            long handle,
            String camera,
            int width,
            int height,
            int rowStride,
            long captureNanos,
            byte[] rgba) {
        nativeFrame(handle, camera, width, height, rowStride, captureNanos, rgba);
    }

    /** Destroys the engine associated with handle; repeated destruction is harmless. */
    public static void destroy(long handle) {
        nativeDestroy(handle);
    }

    private static native int nativeAbiVersion();

    private static native long nativeCreate(String opModeDisplayName);

    private static native byte[] nativeUpdate(long handle, byte[] input);

    private static native void nativeFrame(
            long handle,
            String camera,
            int width,
            int height,
            int rowStride,
            long captureNanos,
            byte[] rgba);

    private static native void nativeDestroy(long handle);
}
