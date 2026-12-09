package org.firstinspires.ftc.teamcode.utils.zones;

import com.skeletonarmy.marrow.zones.Point;
import com.skeletonarmy.marrow.zones.PolygonZone;

public class ParkZone {

    public static PolygonZone zone;

    public static PolygonZone get() {
        if (zone == null) {
            zone = new PolygonZone(
                    new Point(0, 94.33),
                    new Point(11, 94.33),
                    new Point(11, 117.92),
                    new Point(0, 117.92)
            );
        }
        return zone;
    }
}
