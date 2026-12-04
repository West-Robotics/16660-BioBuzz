package org.firstinspires.ftc.teamcode.vision

/** Returns two disabled preview IDs when the SDK cannot allocate distinct view containers. */
internal fun safePreviewIds(ids: IntArray?): IntArray {
    if (ids == null || ids.size < 2 || ids[0] == 0 || ids[1] == 0 || ids[0] == ids[1]) {
        return IntArray(2) { 0 }
    }
    return ids
}
