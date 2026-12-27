package org.firstinspires.ftc.teamcode.pedro.teleop.methods;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;

import android.util.Size;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;
import java.util.List;

/**
 * Arducam on the turret that aims the turret at your hive using only the camera.
 * Make it in init(), then every loop call update() and aimTurret().
 */
public class VisionPortalCamera {

    // Size of one tag (the black square's edge), in inches.
    private static final double TagSize = 3.25;

    private AprilTagProcessor atp;
    private VisionPortal vp;
    private List<AprilTagDetection> tags = new ArrayList<>();

    // True when there is a new camera picture that the aiming hasn't used yet.
    private boolean newPicture = false;

    // Which hive cell the turret is locked onto (0 or 1), or -1 for none yet.
    private int lockedCell = -1;
    private long lockedCellLastSeenMs = 0;

    public VisionPortalCamera(HardwareMap hardwareMap) {
        // Tell the camera how big tags 30-45 are, so it can measure them.
        AprilTagLibrary.Builder library = new AprilTagLibrary.Builder();
        for (int id = 30; id <= 45; id++) {
            library.addTag(id, "Tag " + id, TagSize, DistanceUnit.INCH);
        }

        atp = new AprilTagProcessor.Builder()
                .setTagLibrary(library.build())
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .setDrawTagID(true)
                .setDrawTagOutline(true)
                .setDrawAxes(true)
                .setDrawCubeProjection(true)
                .build();
        atp.setDecimation(3);

        vp = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Arducam"))
                //if you get error swtich it to 640 400 bcuz this res might not be compltely support on the ov9281
                .setCameraResolution(new Size(1280, 720))
               // .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .addProcessor(atp)
                .build();
    }

    // Gets the newest tags from the camera. Call this every loop.
    public void update() {
        // getFreshDetections() is null when the camera hasn't taken a new picture since last time
        List<AprilTagDetection> fresh = atp.getFreshDetections();
        if (fresh != null) {
            tags = fresh;
            newPicture = true;
        }
    }

    // Every tag the camera sees right now.
    public List<AprilTagDetection> getDetectedTags() {
        return tags;
    }

    /**
     * How far left (+) or right (-) the middle of your hive cell is from where the camera points, in degrees.
     * Red tags: 30-33 and 34-37. Blue tags: 38-41 and 42-45.
     * Locks onto one cell (first pick = the one with more tags) and ignores upside-down (tipped) tags.
     * Returns NaN if the camera can't see your hive.
     */
    public double getHiveBearing(boolean redAlliance) {
        int firstTag = redAlliance ? 30 : 38;
        double[] centerRightSum = new double[2];   // how far right of the camera the cell middle is (inches)
        double[] centerAheadSum = new double[2];   // how far in front of the camera it is (inches)
        int[] tagCount = new int[2];

        for (AprilTagDetection detection : tags) {
            if (!(detection instanceof AprilTagSingleDetection)) continue;
            AprilTagSingleDetection tag = (AprilTagSingleDetection) detection;

            if (tag.id < firstTag || tag.id >= firstTag + 8) continue; // not our alliance
            if (tag.ftcPose == null) continue;                          // no measurement
            if (tag.decisionMargin < 20) continue;                      // blurry or fake reading
            if (Math.abs(tag.ftcPose.roll) >= 90) continue;             // upside down = tipped cell (same rule as LimelightVision)

            int cell = (tag.id - firstTag) / 4;  // 0 or 1
            int slot = (tag.id - firstTag) % 4;  // which of the 4 tags in the cell (0 = leftmost)

            // Each tag knows how far it sits from the cell's middle (TagGeometry),
            // so each one can point at the middle by itself. Tags flickering in and out don't shift the aim.
            centerRightSum[cell] += tag.ftcPose.x - TagGeometry.tagXFromCluster(slot);
            centerAheadSum[cell] += tag.ftcPose.y;
            tagCount[cell]++;
        }

        // Only pick a new cell if the locked one has been out of view for half a second
        long nowMs = System.currentTimeMillis();
        if (lockedCell >= 0 && tagCount[lockedCell] > 0) {
            lockedCellLastSeenMs = nowMs;
        } else if (lockedCell < 0 || nowMs - lockedCellLastSeenMs > 500) {
            if (tagCount[0] == 0 && tagCount[1] == 0) return Double.NaN;
            lockedCell = tagCount[1] > tagCount[0] ? 1 : 0;  // first pick the cell with more tags
            lockedCellLastSeenMs = nowMs;
        } else {
            return Double.NaN;  // if the cell is briefly out of view the turret just stays still doesnt jump
        }

        // Angle to the cell's middle. + = left, same as ftcPose.bearing.
        double right = centerRightSum[lockedCell] / tagCount[lockedCell];
        double ahead = centerAheadSum[lockedCell] / tagCount[lockedCell];
        return Math.toDegrees(Math.atan2(-right, ahead));
    }

    // Which cell the turret is locked onto (0 or 1), or -1 if none yet.
    public int getLockedCell() {
        return lockedCell;
    }

    // Forget the locked cell, so the next aim picks again (e.g. after a cell tips).
    public void resetCellLock() {
        lockedCell = -1;
    }

    /**
     * Turns the turret toward your hive using only the camera. Call every loop after update().
     * Returns true if it can see the hive. If not, the turret stays where it is.
     */
    public boolean aimTurret(Turret turret, boolean redAlliance) {
        double bearing = getHiveBearing(redAlliance);
        if (Double.isNaN(bearing)) return false;

        // Only react to each new picture once so the turret doesn't overshoot
        if (!newPicture) return true;
        newPicture = false;

        if (Math.abs(bearing) < 1.0) return true;

        // TODO: IF THE TURRET IS TURNING AWAY FROM THE HIVE CHANGE THE POSITIVE TO NEGATIVE
        turret.setFacingDegrees(turret.getFacingDegrees() + bearing * 0.5);
        return true;
    }


    // shows camera picture in ftc dash
    public VisionPortal getPortal() {
        return vp;
    }

    //turns camera off
    public void close() {
        vp.close();
    }
}
