package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;

public class Constants {
    public enum Quadrant {
        BLUE_AUDIENCE,
        BLUE_SCORING,
        RED_AUDIENCE,
        RED_SCORING
    }
    public enum Alliance {
        RED,
        BLUE
    }

    public enum ParkingSpot {
        INSIDE,
        CORNER
    }
/*
    public enum Station {
        A, // home prime shooting position
        B, // opposite prime shooting position
        C, // home secondary shooting position from the corner
        G, // garden
        F1, // side wall flower
        F2, // opposite wall flower
        F3, // opposite secondary shooting position, angled from flower
        P // parking space
    }
*/
    public enum Station {
        A(88, 130, 90),
        B(80, 9.625, 270),
        C(117.5,126.5,55),
        G(132, 130, 90),
        F1(122.275, 95, 0),
        F2(95, 19.625, 270),
//        F3(95, 19.625, 285),
        F3(95, 18, 285),
        P1(131.9,  19, 270),
        P2(131.9,  51.5,270);

        private static final double FIELD = 141.5;
        private final double x, y, headingDeg; // blue-side values

        Station(double x, double y, double headingDeg) {
            this.x = x; this.y = y; this.headingDeg = headingDeg;
        }

        public Pose forAlliance(Alliance a) {
            if (a == Alliance.BLUE) {
                return new Pose(x, y, Math.toRadians(headingDeg));
            }
            // 180° rotation about field center
            return new Pose(FIELD - x, FIELD - y, Math.toRadians((headingDeg + 180) % 360));
        }
    }

}
