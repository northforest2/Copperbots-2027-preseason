// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package first.robot.mechanisms.vision;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Inches;

import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

public class VisionConstants {
        // AprilTag layout
        public static Field aprilTagLayout = Field.loadField(Fields.FRC_2026_REBUILT_WELDED);

        // Camera names, must match names configured on coprocessor
        public static String rightCamera = "right";
        public static String leftCamera = "left";

        // new transforms for positions of angled cameras
        public static Transform3d rightCameraTransform3d = new Transform3d(
                        // translation
                        Inches.of(/* to thr FRONT(+) of the robot */ 0),
                        Inches.of(/* to the LEFT(+) of the robot */ -12.747303),
                        Inches.of(/* to the top(+) from the floor */ 3.667683),
                        // rotation
                        new Rotation3d(
                                        Degrees.of(/* roll counter-clockwise, (+) is right*/ 0), 
                                        Degrees.of(/* pitch counter-clockwise, (-) is up*/ -30), 
                                        Degrees.of(/* yaw counter-clockwise, (+) is left */-90) 
                        ));

        public static Transform3d leftCameraTransform3d = new Transform3d(
                        // translation
                        Inches.of(/* to thr FRONT(+) of the robot */ 0),
                        Inches.of(/* to the LEFT(+) of the robot */ 12.747303),
                        Inches.of(/* to the top(+) from the floor */ 3.667683),
                        // rotation
                        new Rotation3d(
                                        Degrees.of(/* roll counter-clockwise, (+) is right*/ 0), 
                                        Degrees.of(/* pitch counter-clockwise, (-) is up*/ -30), 
                                        Degrees.of(/* yaw counter-clockwise, (+) is left */ 90)
                        ));

        // Basic filtering thresholds
        public static double maxAmbiguity = 0.3;
        public static double maxZError = 0.75;
        public static double maxYAngle = 30;

        // Standard deviation baselines, for 1 meter distance and 1 tag
        // (Adjusted automatically based on distance and # of tags)
        public static double linearStdDevBaseline = 0.02; // Meters
        public static double angularStdDevBaseline = 0.06; // Radians

        // Standard deviation multipliers for each camera
        // (Adjust to trust some cameras more than others)
        public static double[] cameraStdDevFactors = new double[] {
                        1.0, // Camera 0
                        1.0 // Camera 1
        };

        // Multipliers to apply for MegaTag 2 observations
        public static double linearStdDevMegatag2Factor = 0.5; // More stable than full 3D solve
        public static double angularStdDevMegatag2Factor = Double.POSITIVE_INFINITY; // No rotation data available

        // The standard deviations of our vision estimated poses, which affect
        // correction rate
        // (Fake values. Experiment and determine estimation noise on an actual robot.)
        public static final Matrix<N3, N1> singleTagStdDevs = VecBuilder.fill(4, 4, 8);
        public static final Matrix<N3, N1> multiTagStdDevs = VecBuilder.fill(0.5, 0.5, 1);

}
