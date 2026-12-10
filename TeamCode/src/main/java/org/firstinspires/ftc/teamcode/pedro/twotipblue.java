package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class twotipblue {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(83.9868, 133.3136, 0);
    private final Pose path1 = poseFactory.of(84, 120, 270);
    private final Pose point2Start = poseFactory.of(84, 120, 0);
    private final Pose point2 = poseFactory.of(133.3266, 130.0251, 90);
    private final Pose point2Control1 = poseFactory.of(110.8503, 117.4815, 0);
    private final Pose point3Start = poseFactory.of(133.3266, 130.0251, 90);
    private final Pose point3 = poseFactory.of(84.1527, 23.009, 90);
    private final Pose point3Control1 = poseFactory.of(112.5734, 63.0223, 0);
    private final Pose point3Control2 = poseFactory.of(130.4306, 29.0832, 0);
    private final Pose point4Start = poseFactory.of(84.1527, 23.009, 0);
    private final Pose point4 = poseFactory.of(116.855, 94.2985, 0);
    private final Pose point4Control1 = poseFactory.of(118.5258, 24.9583, 0);
    private final Pose point5Start = poseFactory.of(116.855, 94.2985, 0);
    private final Pose point5 = poseFactory.of(126.619, 94.5596, 0);
    private final Pose point6Start = poseFactory.of(126.619, 94.5596, 0);
    private final Pose point6 = poseFactory.of(84.0646, 23.0786, 90);
    private final Pose point6Control1 = poseFactory.of(118.7869, 25.2194, 0);
    private final Pose point7Start = poseFactory.of(84.0646, 23.0786, 270);
    private final Pose point7 = poseFactory.of(94.7685, 23.0786, 270);
    private final Pose point8Start = poseFactory.of(94.7685, 23.0786, 270);
    private final Pose point8 = poseFactory.of(94.7162, 15.8208, 270);
    private final Pose point9Start = poseFactory.of(94.7162, 15.8208, 270);
    private final Pose point9 = poseFactory.of(84.0124, 22.8697, 90);
    private final Pose point9Control1 = poseFactory.of(92.2622, 21.4078, 0);
    private final Pose point10Start = poseFactory.of(84.0124, 22.8697, 90);
    private final Pose point10 = poseFactory.of(134.0334, 23.4963, 180);

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.curve(point2Start, point2Control1, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.curve(point3Start, point3Control1, point3Control2, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.curve(point4Start, point4Control1, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.line(point5Start, point5).linear(point5Start, point5);
    }

    public Path path6() {
        return Paths.curve(point6Start, point6Control1, point6).linear(point6Start, point6);
    }

    public Path path7() {
        return Paths.line(point7Start, point7).linear(point7Start, point7);
    }

    public Path path8() {
        return Paths.line(point8Start, point8).linear(point8Start, point8);
    }

    public Path path9() {
        return Paths.curve(point9Start, point9Control1, point9).linear(point9Start, point9);
    }

    public Path path10() {
        return Paths.line(point10Start, point10).linear(point10Start, point10);
    }
}
