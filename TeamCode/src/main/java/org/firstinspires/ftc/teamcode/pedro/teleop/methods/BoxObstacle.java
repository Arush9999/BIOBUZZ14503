package org.firstinspires.ftc.teamcode.pedro.teleop.methods;

public class BoxObstacle {
    public double minX, minY, maxX, maxY, influenceRadius, kRep;

    public BoxObstacle(double minX, double minY, double maxX, double maxY, double influenceRadius, double kRep) {
        this.minX = Math.min(minX, maxX);
        this.maxX = Math.max(minX, maxX);
        this.minY = Math.min(minY, maxY);
        this.maxY = Math.max(minY, maxY);
        this.influenceRadius = influenceRadius;
        this.kRep = kRep;
    }

    public double gap(double x, double y, double robotRadius) {
        double cx = Math.max(minX, Math.min(x, maxX));
        double cy = Math.max(minY, Math.min(y, maxY));
        return Math.hypot(x - cx, y - cy) - robotRadius;
    }
}
