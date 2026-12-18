package org.firstinspires.ftc.teamcode.biobuzz.auto;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Did our HIVE tip? Uses the Limelight's AprilTag pipeline.
 *
 * From the BIOBUZZ manual (9.6 / 9.9): each HIVE has 2 CELLS and one of them always faces up. A TIP swaps them. Each
 * CELL has 4 tags (36h11, 3.25 in) on its bottom face:
 *   red  30-33 opposite the audience, 34-37 audience side
 *   blue 38-41 audience side,         42-45 opposite the audience
 *
 * The auto only checks from a spot it shoots that CELL from, looking at the CELL on the robot's side (the near one).
 * Seen on the robot 2026-12-16 (camera tilted 45 deg up, about 9.5 in high):
 *   near CELL up     -> its bottom face is toward the camera, its tags are read   -> NOT_TIPPED
 *   near CELL tipped -> it swings down and turns its opening to the camera, no tags -> TIPPED
 * The far CELL's tags are hidden behind the near one, so TIPPED rests on NOT seeing tags: something blocking the view
 * reads as TIPPED. A camera that sends nothing reads UNKNOWN.
 *
 * To test: init a 3 Tip Detect auto facing a CELL; telemetry says whether its tags are seen.
 */
class HiveTipDetector {

    // ================= TUNE =================
    private static final String LIMELIGHT_NAME = "limelight";
    /** "BioBuzzHive" pipeline on the Limelight: 36h11, 82.55 mm, no ID filter. Red and blue share it. */
    private static final int APRILTAG_PIPELINE = 3;
    /** true = the audience side of the field is the y = 0 side (checked 2026-12-16: red's start end reads 34-37). */
    private static final boolean AUDIENCE_IS_LOW_Y = true;
    /** Readings with a near CELL tag in them that prove the CELL is still up. */
    private static final int SEEN_FRAMES_FOR_UP = 3;
    /** Watch at least this long, and this many readings, with no tag at all before calling it TIPPED. */
    private static final double TIPPED_LOOK_SEC = 0.5;
    private static final int TIPPED_MIN_FRAMES = 10;
    private static final long MAX_STALENESS_MS = 100;
    // =======================================

    enum Verdict { TIPPED, NOT_TIPPED, UNKNOWN }

    private final Limelight3A limelight; // null = not in the robot config
    private final boolean blue;
    private int frames = 0, seenFrames = 0;
    private long firstFrameNanos = 0;
    private double lastFrameTime = -1;

    HiveTipDetector(HardwareMap hardwareMap, boolean blue) {
        this.blue = blue;
        limelight = hardwareMap.tryGet(Limelight3A.class, LIMELIGHT_NAME);
        if (limelight != null) {
            limelight.pipelineSwitch(APRILTAG_PIPELINE);
            limelight.start();
        }
    }

    /** Forget the readings of the last check. */
    void reset() {
        frames = 0;
        seenFrames = 0;
        lastFrameTime = -1;
    }

    /**
     * Call every loop while standing still at a check spot.
     * @param highY true = the robot is in the top half of the field (y > 72), so the near CELL is the high-y one
     * @return null while still looking
     */
    Verdict sample(boolean highY) {
        if (limelight == null) return Verdict.UNKNOWN;
        LLResult result = fresh();
        if (result != null && result.getControlHubTimeStamp() != lastFrameTime) {
            lastFrameTime = result.getControlHubTimeStamp();
            if (frames == 0) firstFrameNanos = System.nanoTime();
            frames++;
            if (seesNearCell(result, highY)) seenFrames++;
        }
        if (seenFrames >= SEEN_FRAMES_FOR_UP) return Verdict.NOT_TIPPED;
        boolean lookedLongEnough = frames >= TIPPED_MIN_FRAMES
                && (System.nanoTime() - firstFrameNanos) / 1e9 >= TIPPED_LOOK_SEC;
        return lookedLongEnough && seenFrames == 0 ? Verdict.TIPPED : null;
    }

    /** The answer from whatever was seen (used when the check times out). */
    Verdict majority() {
        if (seenFrames >= SEEN_FRAMES_FOR_UP) return Verdict.NOT_TIPPED;
        // A sighting or two is not enough either way.
        return seenFrames == 0 && frames >= TIPPED_MIN_FRAMES ? Verdict.TIPPED : Verdict.UNKNOWN;
    }

    /** One telemetry line: what the camera sees of the near CELL right now. */
    String describe(boolean highY) {
        if (limelight == null) return "NOT FOUND \"" + LIMELIGHT_NAME + "\" in config";
        int first = firstId(highY);
        LLResult result = fresh();
        return String.format("near CELL IDs %d-%d: %s", first, first + 3,
                result == null ? "NO DATA from camera" : seesNearCell(result, highY) ? "SEEN (up)" : "not seen");
    }

    void stop() {
        if (limelight != null) limelight.stop();
    }

    /** The newest reading from our pipeline, tags or not (isValid() is false when it sees none). null = no data. */
    private LLResult fresh() {
        LLResult result = limelight.getLatestResult();
        return result != null && result.getStaleness() <= MAX_STALENESS_MS
                && result.getPipelineIndex() == APRILTAG_PIPELINE ? result : null;
    }

    /** First of the 4 tag IDs on our alliance's near CELL. */
    private int firstId(boolean highY) {
        boolean audienceSide = highY != AUDIENCE_IS_LOW_Y;
        if (blue) return audienceSide ? 38 : 42;
        return audienceSide ? 34 : 30;
    }

    private boolean seesNearCell(LLResult result, boolean highY) {
        int first = firstId(highY);
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            int id = tag.getFiducialId();
            if (id >= first && id <= first + 3) return true;
        }
        return false;
    }
}
