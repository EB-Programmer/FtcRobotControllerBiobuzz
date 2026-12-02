package org.firstinspires.ftc.teamcode.routes;

public class UpCell8Route extends Route {
    public UpCell8Route() {
        super(new UpCell8Path());
    }

    @Override
    public void atStart(RouteActions robot) {
        robot.warmUpShooter();
    }

    @Override
    public void afterPath(int pathNumber, RouteActions robot) {
        switch (pathNumber) {
            case 1: robot.shootWithIntake(); break;
            case 2: robot.intakeOn(); robot.waitMillis(250); break;
            case 5: robot.warmUpShooter(); robot.waitMillis(1000); break;
            case 6: robot.intakeOff(); robot.shootIfTagsInView(); break;
        }
    }
}
