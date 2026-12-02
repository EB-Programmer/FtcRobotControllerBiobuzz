package org.firstinspires.ftc.teamcode.routes;

public class UpCell8TransitRoute extends Route {
    public UpCell8TransitRoute() {
        super(new UpCell8TransitPath());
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
            case 6:
                robot.intakeOff();
                if (robot.shootIfTagsInView()) {
                    // Shot 2 is taken, so skip the trip to the DownCell spot: park the way UpCell8
                    // does, around the outside of the HIVE, with its paths 7 and 8
                    robot.switchToRoute(new UpCell8Route());
                } else {
                    // Path 7 crosses to the DownCell side, so stay clear of our alliance partner
                    // there until this time
                    robot.waitUntilAutonSeconds(15);
                }
                break;
            case 7: robot.warmUpShooter(); break;
            case 8:
                // Path 8 turns 175° on the way to the DownCell spot, and can end before the turn
                // is done
                robot.waitForHeadingMillis(1500);
                robot.waitForCellReady(23);
                robot.shoot();
                break;
        }
    }
}
