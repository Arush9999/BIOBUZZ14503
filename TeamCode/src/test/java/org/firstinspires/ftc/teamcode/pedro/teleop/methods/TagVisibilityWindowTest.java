package org.firstinspires.ftc.teamcode.pedro.teleop.methods;

import static org.firstinspires.ftc.teamcode.pedro.teleop.methods.TagVisibilityWindow.Result.NOT_VISIBLE;
import static org.firstinspires.ftc.teamcode.pedro.teleop.methods.TagVisibilityWindow.Result.UNKNOWN;
import static org.firstinspires.ftc.teamcode.pedro.teleop.methods.TagVisibilityWindow.Result.VISIBLE;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class TagVisibilityWindowTest {

    private static void frames(TagVisibilityWindow w, int n, boolean fresh, int tags) {
        for (int i = 0; i < n; i++) {
            w.addFrame(fresh, tags);
        }
    }

    @Test
    public void unknownUntilFull() {
        TagVisibilityWindow w = new TagVisibilityWindow(10, 3);
        frames(w, 9, true, 4);
        assertFalse(w.isFull());
        assertEquals(UNKNOWN, w.result());
        w.addFrame(true, 4);
        assertEquals(VISIBLE, w.result());
    }

    @Test
    public void tenEmptyFreshFramesIsNotVisible() {
        TagVisibilityWindow w = new TagVisibilityWindow(10, 3);
        frames(w, 10, true, 0);
        assertEquals(NOT_VISIBLE, w.result());
    }

    @Test
    public void staleFramesNeverFillTheWindow() {
        TagVisibilityWindow w = new TagVisibilityWindow(10, 3);
        frames(w, 100, false, 0);
        assertEquals(UNKNOWN, w.result());
        assertEquals(0, w.getFrames());
        assertEquals(100, w.getStaleFrames());
    }

    @Test
    public void oneStrayDetectionIsUnknown() {
        TagVisibilityWindow w = new TagVisibilityWindow(10, 3);
        frames(w, 9, true, 0);
        w.addFrame(true, 2);
        assertEquals(UNKNOWN, w.result());
    }

    @Test
    public void enoughDetectionsIsVisible() {
        TagVisibilityWindow w = new TagVisibilityWindow(10, 3);
        frames(w, 7, true, 0);
        frames(w, 3, true, 1);
        assertEquals(VISIBLE, w.result());
    }

    @Test
    public void oldFramesRollOut() {
        TagVisibilityWindow w = new TagVisibilityWindow(10, 3);
        frames(w, 10, true, 4);
        assertEquals(VISIBLE, w.result());
        frames(w, 10, true, 0);
        assertEquals(NOT_VISIBLE, w.result());
    }

    @Test
    public void resetEmptiesWindow() {
        TagVisibilityWindow w = new TagVisibilityWindow(10, 3);
        frames(w, 10, true, 4);
        w.reset();
        assertEquals(0, w.getFrames());
        assertTrue(w.result() == UNKNOWN);
    }
}
