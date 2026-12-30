package org.firstinspires.ftc.teamcode.pedro.teleop.methods;

/**
 * Rolling window over the last N fresh camera frames: did the target cell's tags show up?
 *
 * <p>A tipped hive hides its tags, so "not visible" means tipped. Only fresh frames (camera
 * streaming, new, not stale) are added, so a dead or lagging camera can never fill the window
 * with zeros. Until the window is full the answer is UNKNOWN.
 *
 * <p>Plain Java with no hardware, so it can be unit tested.
 */
public class TagVisibilityWindow {

    public enum Result { VISIBLE, NOT_VISIBLE, UNKNOWN }

    private final boolean[] seen;
    private final int minVisibleFrames;
    private int count = 0;
    private int next = 0;
    private int staleFrames = 0;

    /**
     * @param size             number of fresh frames to look at (for example 10)
     * @param minVisibleFrames frames in the window that must see tags to call it VISIBLE;
     *                         fewer than this but more than 0 is UNKNOWN
     */
    public TagVisibilityWindow(int size, int minVisibleFrames) {
        this.seen = new boolean[Math.max(1, size)];
        this.minVisibleFrames = Math.max(1, Math.min(minVisibleFrames, seen.length));
    }

    public void reset() {
        count = 0;
        next = 0;
        staleFrames = 0;
    }

    /**
     * @param fresh    camera healthy and this is a new, non-stale frame
     * @param tagCount target cell tags seen in this frame
     */
    public void addFrame(boolean fresh, int tagCount) {
        if (!fresh) {
            staleFrames++;
            return;
        }
        seen[next] = tagCount > 0;
        next = (next + 1) % seen.length;
        if (count < seen.length) {
            count++;
        }
    }

    public boolean isFull() {
        return count == seen.length;
    }

    public int getFrames() {
        return count;
    }

    public int getSize() {
        return seen.length;
    }

    public int getStaleFrames() {
        return staleFrames;
    }

    public int getVisibleFrames() {
        int visible = 0;
        for (int i = 0; i < count; i++) {
            if (seen[i]) {
                visible++;
            }
        }
        return visible;
    }

    public Result result() {
        if (!isFull()) {
            return Result.UNKNOWN;
        }
        int visible = getVisibleFrames();
        if (visible >= minVisibleFrames) {
            return Result.VISIBLE;
        }
        return visible == 0 ? Result.NOT_VISIBLE : Result.UNKNOWN;
    }
}
