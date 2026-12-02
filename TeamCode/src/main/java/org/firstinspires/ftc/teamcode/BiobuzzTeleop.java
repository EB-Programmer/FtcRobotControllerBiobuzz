package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.ftc.drivetrains.Mecanum;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.routes.UpCell8Path;
import org.firstinspires.ftc.teamcode.subsystems.FlowerPlower;
import org.firstinspires.ftc.teamcode.subsystems.HiveAim;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.RobotHardware;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.ShooterMount;
import org.firstinspires.ftc.teamcode.util.FollowerTelemetry;
import org.firstinspires.ftc.teamcode.util.LogLevel;
import org.firstinspires.ftc.teamcode.util.MatchSettings;
import org.firstinspires.ftc.teamcode.util.Utils;

import java.util.List;
import java.util.Locale;

/*
 * Controls for Gamepad 1 (DRIVER):
 *   Left Stick:           Move forward & backward, strafe left & right.
 *                         In driver POV, moves relative to the driver standing position.
 *   Left Trigger:         Turn counterclockwise
 *   Right Trigger:        Turn clockwise
 *   Start + Left Trigger: Toggle robot POV drive (default) and driver POV drive.
 *   A:                    Fast Drive Mode
 *   B:                    Slow Drive Mode
 *   X:                    Auto-aim the nectar shooter (hold)
 *   Y:                    Auto-aim the pollen shooter (hold)
 *
 * Controls for Gamepad 2 (BUTTONS):
 *   Left Bumper:          Reverse intake
 *   Right Bumper:         Intake
 *   Right Trigger:        Shoot pollen (hold)
 *   Left Trigger:         Shoot nectar (hold). With both triggers held, the one pulled first shoots
 *   X:                    Lower flower plower (hold), while FlowerPlower.MOVES_ENABLED is on
 *   Y:                    Warm up the shooter, at the pollen speed
 *
 * Tuning Controls for Gamepad 2 (BUTTONS):
 *   B:                    Cycle through which shooter setting d-pad up/down changes:
 *                         pollen rpm, pollen F, nectar rpm, nectar F, P, I
 *   Dpad Up/Down:         Tune shooter setting chosen with B
 *   Dpad Right/Left:      Tune intake power
 *   A + Dpad Up/Down:     Tune nectar shooter gate position
 *   A + Dpad Right/Left:  Tune pollen shooter gate position
 *   RS + Dpad Up/Down:    Tune flower plower #1 position (RS: right stick pressed in, held)
 *   RS + Dpad Right/Left: Tune flower plower #2 position
 *
 * Either gamepad:
 *   Start + Y:            Toggle alliance. Can be done during INIT.
 *   Start + Dpad Left:    Set telemetry log level to INFO
 *   Start + Dpad Right:   Set telemetry log level to DEBUG
 *
 * Hardware names expected in the robot configuration:
 *   Required:
 *     leftFrontDrive, rightFrontDrive,
 *     leftRearDrive, rightRearDrive    Drive motors
 *     pinpoint                         goBILDA Pinpoint odometry computer
 *   Optional:
 *     shooter1, shooter2               Shooter motors, always run together
 *     shooterGatePollen,
 *     shooterGateNectar                Shooter gate servos, one in front of each shooter
 *     intake                           Intake motor
 *     limelight                        Limelight 3A camera
 *     indicatorLight1, indicatorLight2 Indicator lights, configured as servos
 *     flowerPlower1, flowerPlower2     Flower plower servos, both turning one bar
 *
 */

@TeleOp(name = "EB Teleop", group = "EBBiobuzz")
public class BiobuzzTeleop extends LinearOpMode {
    private static final double DRIVE_HIGH_POWER = 1.0;
    private static final double DRIVE_LOW_POWER = 0.4;

    // Each shooter's target speed. Static so a value tuned with the d-pad carries over to the next
    // run, until the robot app restarts.
    private static double pollenRpm = 3700;
    private static double nectarRpm = 3850;
    // The shooter's speed control coefficients, tuned with the d-pad: P, I and D shared by both
    // shooters, which spin the same motors, and F for pollen; nectar has its own F. Static like
    // pollenRpm; tuned values only last until the robot app restarts, so copy them into
    // Shooter.VELOCITY_PIDF and Shooter.NECTAR_F.
    private static final PIDFCoefficients shooterPidf =
            new PIDFCoefficients(Shooter.VELOCITY_PIDF);
    private static double nectarF = Shooter.NECTAR_F;
    // The intake's power, tuned with the d-pad. Static like pollenRpm; auton always uses
    // Intake.DEFAULT_POWER, so copy a tuned value there.
    private static double intakePower = Intake.DEFAULT_POWER;

    /** The shooter settings d-pad up/down can change, in the order B steps through them. */
    private enum ShooterSetting {
        POLLEN_RPM("pollen RPM"), POLLEN_F("pollen F"), NECTAR_RPM("nectar RPM"),
        NECTAR_F("nectar F"), P("P"), I("I");

        final String label;

        ShooterSetting(String label) {
            this.label = label;
        }
    }
    private ShooterSetting shooterSetting = ShooterSetting.POLLEN_RPM;
    // The shooter whose trigger is shooting, or null while neither is
    private ShooterMount triggerShooter = null;
    // The shooter whose F the motors have, so it's only sent when it changes
    private ShooterMount pidfShooter = ShooterMount.POLLEN;
    // Whether gamepad 2 Y has the shooter warming up, between shots
    private boolean warmingUp = false;
    private boolean warmUpButtonWasDown = false;
    private boolean plowerButtonWasDown = false;

    private RobotHardware hardware;
    private Follower follower;
    private Mecanum drivetrain;
    private Shooter shooter;
    private Intake intake;
    private HiveAim hiveAim;
    private final LogLevel logLevel = new LogLevel();
    private boolean fastDriveMode = true;
    // Whether the left stick moves the robot relative to the driver rather than to the robot's
    // front
    private boolean driverViewDrive = false;
    private boolean leftTriggerWasDown = false;
    private boolean redAlliance = true;
    // Where redAlliance and the starting pose came from, for telemetry. While the alliance is
    // still the default, its note is a reminder of how to change it instead.
    private String allianceSource = "Start + Y to change";
    private String poseSource = "started at UpCell start";

    @Override
    public void runOpMode() {
        initHardware();

        // Wait for the game to start (driver presses START). Alliance can be chosen meanwhile.
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);  // for Utils.column()
        while (opModeInInit()) {
            toggleAlliance();
            logLevel.update(gamepad1, gamepad2);
            follower.update();  // keeps odometry current, for remembering where the HIVE is
            hardware.updateHiveAim(redAlliance, null);
            hardware.addInitTelemetry(telemetry);
            addPoseTelemetry();
            addAimTelemetry();
            telemetry.addData(Utils.column("Log"), logLevel.describe());
            telemetry.update();
        }
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.CLASSIC);
        if (isStopRequested()) {
            hardware.stop();
            return;
        }

        follower.startTeleopDrive();
        // setTeleOpDrive() reads the robot's heading from what the follower's last update() saw
        // once teleop drive is on, so one update() is needed before drive() calls it the first
        // time -- otherwise that first call hits a null pose and crashes
        follower.update();
        hardware.flowerPlower.up();

        // run until the end of the match (driver presses STOP)
        while (opModeIsActive()) {
            toggleAlliance();
            logLevel.update(gamepad1, gamepad2);
            hardware.updateHiveAim(redAlliance, heldAimShooter());
            drive();
            useDpad();
            runFlowerPlower();
            shoot();
            runIntake();
            updateTelemetry();
        }

        hardware.stop();
    }

    private void initHardware() {
        // Both starting poses (see takeMatchSettings()) are in field coordinates
        hardware = new RobotHardware(hardwareMap, telemetry, true);
        follower = hardware.follower;
        shooter = hardware.shooter;
        shooter.setVelocityPidf(shooterPidf);
        intake = hardware.intake;
        intake.setPower(intakePower);
        hiveAim = hardware.hiveAim;
        drivetrain = (Mecanum) follower.getDrivetrain();
        takeMatchSettings();
    }

    /**
     * Picks up the alliance and robot pose that EB Auton left in MatchSettings, if any. Without a
     * pose from auton, the robot starts at the UpCell routes' start pose.
     */
    private void takeMatchSettings() {
        if (MatchSettings.redAlliance != null) {
            redAlliance = MatchSettings.redAlliance;
            allianceSource = "from auton";
        }
        if (MatchSettings.autonEndPose != null) {
            follower.setStartingPose(MatchSettings.autonEndPose);
            MatchSettings.autonEndPose = null;
            poseSource = "from auton";
        } else {
            follower.setStartingPose(new UpCell8Path().path1().getPose(0));
        }
    }

    /** Hold Start and press Y, on either gamepad, to switch alliance. */
    private void toggleAlliance() {
        for (Gamepad gamepad : new Gamepad[]{gamepad1, gamepad2}) {
            // Read every pass, so a Y press made without Start held is used up rather than
            // counted once Start is pressed
            boolean yPressed = gamepad.yWasPressed();
            if (yPressed && gamepad.start) {
                redAlliance = !redAlliance;
                allianceSource = "set with Start + Y";
            }
        }
    }

    private void drive() {
        // Check if FastMode is being toggled on or off
        if (gamepad1.a) {
            fastDriveMode = true;
        } else if (gamepad1.b) {
            fastDriveMode = false;
        }

        // Hold Start and pull the left trigger to switch driver's view drive on or off. The
        // trigger is checked every pass so each pull counts once, as it starts.
        boolean leftTriggerDown = gamepad1.left_trigger > 0.5;
        if (gamepad1.start && leftTriggerDown && !leftTriggerWasDown) {
            driverViewDrive = !driverViewDrive;
        }
        leftTriggerWasDown = leftTriggerDown;

        // The left stick moves the robot fwd/back and strafes left/right
        // The triggers turn the robot counterclockwise and clockwise, except while Start is held,
        // so Start + left trigger doesn't spin the robot
        double drive = -gamepad1.left_stick_y;
        double strafe = -gamepad1.left_stick_x;
        double turn = gamepad1.start ? 0 : gamepad1.left_trigger - gamepad1.right_trigger;

        // Auto-aim replaces the driver's turn input while gamepad1 Y or X is held, when it has
        // something to aim at (see HiveAim.isControllingTurn)
        if (hiveAim.isControllingTurn()) {
            turn = hiveAim.getTurn();
        }

        double powerLimit = fastDriveMode ? DRIVE_HIGH_POWER : DRIVE_LOW_POWER;

        // If turning during Low Power Mode: decrease max speed even more for fine-tune aiming
        if (!fastDriveMode && Math.abs(drive) < 0.01 && Math.abs(strafe) < 0.01) {
            powerLimit /= 2;
        }

        // setMaxPower scales all wheel powers down proportionally (rather than clipping) when
        // the requested drive exceeds it, so slow mode stays proportional to the joystick input.
        follower.setMaxPower(powerLimit);
        // Robot centric: forward is the robot's front. Otherwise Pedro Pathing's field centric
        // drive, where forward is the field's +x and left its +y -- in the red alliance's field
        // coordinates, which every OpMode uses, that's away from the driver and to their left.
        follower.setTeleOpDrive(drive, strafe, turn, !driverViewDrive);
        follower.update();
    }

    /**
     * The shooter whose aim button is held on gamepad 1: Y for pollen, X for nectar. Null when
     * neither or both are held, or while Start is held, since Start + Y toggles the alliance.
     */
    private ShooterMount heldAimShooter() {
        if (gamepad1.start || gamepad1.x == gamepad1.y) {
            return null;
        }
        return gamepad1.y ? ShooterMount.POLLEN : ShooterMount.NECTAR;
    }

    /**
     * Gamepad 2 X holds the flower plower DOWN; letting go brings it back UP. It only moves as X
     * goes down or up, so a servo nudged for tuning stays put until then.
     */
    private void runFlowerPlower() {
        boolean plowerButtonDown = gamepad2.x;
        if (plowerButtonDown && !plowerButtonWasDown) {
            hardware.flowerPlower.down();
        } else if (!plowerButtonDown && plowerButtonWasDown) {
            hardware.flowerPlower.up();
        }
        plowerButtonWasDown = plowerButtonDown;
    }

    /**
     * The right trigger shoots pollen while held and the left trigger nectar (see ShotControl):
     * each at its own speed and F, opening just its own gate. With both held, the one pulled first
     * keeps shooting; letting it go stops the shot, and the other starts a new one. Y warms the
     * shooter up between shots, at the pollen speed. B chooses the shooter setting the d-pad tunes
     * (see useDpad()).
     */
    private void shoot() {
        // Read every pass, so a press made with Start held is used up rather than counted later
        boolean settingPressed = gamepad2.bWasPressed();
        // toggleAlliance() already uses up yWasPressed(), so a Y press is caught here as the
        // button going down. A press that starts with Start held is the alliance toggle's.
        boolean warmUpButtonDown = gamepad2.y;
        boolean warmUpPressed = warmUpButtonDown && !warmUpButtonWasDown && !gamepad2.start;
        warmUpButtonWasDown = warmUpButtonDown;
        if (!shooter.isPresent()) {
            return;
        }
        if (settingPressed && !gamepad2.start) {
            ShooterSetting[] settings = ShooterSetting.values();
            shooterSetting = settings[(shooterSetting.ordinal() + 1) % settings.length];
        }
        boolean pollenTrigger = gamepad2.right_trigger > 0.25;
        boolean nectarTrigger = gamepad2.left_trigger > 0.25;
        ShooterMount wanted = triggerShooter == ShooterMount.POLLEN && pollenTrigger
                ? ShooterMount.POLLEN
                : triggerShooter == ShooterMount.NECTAR && nectarTrigger ? ShooterMount.NECTAR
                : pollenTrigger ? ShooterMount.POLLEN
                : nectarTrigger ? ShooterMount.NECTAR
                : null;
        if (wanted != triggerShooter) {
            // A trigger let go, or the other one taking over, ends the shot; a new one starts
            // fresh, with its own gate
            hardware.shotControl.stop();
            triggerShooter = wanted;
        }
        if (wanted != null) {
            // Shooting ends warm-up, so letting go of the trigger stops the shooter
            warmingUp = false;
            usePidfFor(wanted);
            hardware.shotControl.update(true, rpmFor(wanted), wanted);
            return;
        }
        if (warmUpPressed) {
            warmingUp = !warmingUp;
        }
        if (warmingUp) {
            usePidfFor(ShooterMount.POLLEN);
            hardware.shotControl.warmUp(pollenRpm);
        } else {
            hardware.shotControl.stop();
        }
    }

    /**
     * Gamepad 2's d-pad: up/down tunes the shooter setting chosen with B and right/left the
     * intake's power, or they move the gate servos instead while A is held, and the flower
     * plower's servos while the right stick is held pressed in. Each press is read
     * here once, every pass, so a press made with Start held (Start + d-pad sets the telemetry
     * level) is used up rather than counted later.
     */
    private void useDpad() {
        boolean upPressed = gamepad2.dpadUpWasPressed();
        boolean downPressed = gamepad2.dpadDownWasPressed();
        boolean rightPressed = gamepad2.dpadRightWasPressed();
        boolean leftPressed = gamepad2.dpadLeftWasPressed();
        if (gamepad2.start) {
            return;
        }
        if (gamepad2.a) {
            hardware.gates.pollen.nudgeServo(rightPressed, leftPressed);
            hardware.gates.nectar.nudgeServo(upPressed, downPressed);
            return;
        }
        if (gamepad2.right_stick_button) {
            hardware.flowerPlower.nudgeServo1(upPressed, downPressed);
            hardware.flowerPlower.nudgeServo2(rightPressed, leftPressed);
            return;
        }
        if ((upPressed || downPressed) && shooter.isPresent()) {
            tuneShooterSetting(upPressed, downPressed);
        }
        if ((rightPressed || leftPressed) && intake.isPresent()) {
            intakePower = Utils.tuneConstant(intakePower, rightPressed, leftPressed, 0.05, 1.0);
            intake.setPower(intakePower);
        }
    }

    /** Nudges the shooter setting chosen with B up or down a step. */
    private void tuneShooterSetting(boolean upPressed, boolean downPressed) {
        switch (shooterSetting) {
            case POLLEN_RPM:
                pollenRpm = Utils.tuneConstant(
                        pollenRpm, upPressed, downPressed, 50, Shooter.MAX_RPM);
                return;
            case NECTAR_RPM:
                nectarRpm = Utils.tuneConstant(
                        nectarRpm, upPressed, downPressed, 50, Shooter.MAX_RPM);
                return;
            case POLLEN_F:
                shooterPidf.f = Utils.tuneConstant(shooterPidf.f, upPressed, downPressed, 0.1, 50);
                break;
            case NECTAR_F:
                nectarF = Utils.tuneConstant(nectarF, upPressed, downPressed, 0.1, 50);
                break;
            case P:
                shooterPidf.p = Utils.tuneConstant(shooterPidf.p, upPressed, downPressed, 5, 200);
                break;
            case I:
                shooterPidf.i = Utils.tuneConstant(shooterPidf.i, upPressed, downPressed, 0.05, 5);
                break;
        }
        sendPidf();
    }

    private double rpmFor(ShooterMount which) {
        return which == ShooterMount.NECTAR ? nectarRpm : pollenRpm;
    }

    /** Gives the motors which shooter's F, with the shared P, I and D, if they don't have it. */
    private void usePidfFor(ShooterMount which) {
        if (which != pidfShooter) {
            pidfShooter = which;
            sendPidf();
        }
    }

    /** Sends the motors the PIDF for pidfShooter, after it or a tuned value changes. */
    private void sendPidf() {
        shooter.setVelocityPidf(new PIDFCoefficients(shooterPidf.p, shooterPidf.i, shooterPidf.d,
                pidfShooter == ShooterMount.NECTAR ? nectarF : shooterPidf.f));
    }

    /**
     * Each bumper turns its direction on with one press and off with the next; pressing one while
     * the other direction is running switches straight over. The d-pad sets the power (see
     * useDpad()).
     */
    private void runIntake() {
        boolean forwardPressed = gamepad2.rightBumperWasPressed();
        boolean reversePressed = gamepad2.leftBumperWasPressed();
        if (!intake.isPresent()) {
            return;
        }
        Intake.State state = intake.getState();
        if (forwardPressed) {
            intake.set(state == Intake.State.FORWARD ? Intake.State.OFF : Intake.State.FORWARD);
        } else if (reversePressed) {
            intake.set(state == Intake.State.REVERSE ? Intake.State.OFF : Intake.State.REVERSE);
        }
    }

    /** A caption for a line shown on both screens: lined up in a column on the init screen. */
    private String caption(String name) {
        return opModeInInit() ? Utils.column(name) : name;
    }

    private void addPoseTelemetry() {
        telemetry.addData(caption("Pose"), "%s (%s)",
                FollowerTelemetry.describePose(follower.getPose()), poseSource);
    }

    /** Which alliance is aimed at and what the camera sees, shown during init and driving. */
    private void addAimTelemetry() {
        telemetry.addData(caption("Aim"), "%s (%s), %s",
                redAlliance ? "RED" : "BLUE", allianceSource, hiveAim.describeStatus());
        telemetry.addData(caption("HIVE"), hiveAim.describeHive());
        if (logLevel.isDebug()) {
            hiveAim.addTagTelemetry(telemetry);
        }
    }

    private void updateTelemetry() {
        telemetry.addData("Fast Drive Mode", fastDriveMode);
        if (intake.isPresent()) {
            telemetry.addData("Intake", "%s, power %.2f (gamepad 2 d-pad right/left)",
                    intake.getState().name().toLowerCase(Locale.US), intakePower);
        } else {
            telemetry.addData("Intake", "not found -- intake controls disabled");
        }
        if (shooter.isPresent()) {
            telemetry.addData("Shooter Target RPM", "pollen %.0f, nectar %.0f",
                    pollenRpm, nectarRpm);
            telemetry.addData("Shooter Warm-up", warmingUp
                    ? "on (gamepad 2 Y to stop)"
                    : "off (gamepad 2 Y to start)");
            telemetry.addData("Shooter RPM", shooter.describeRpm());
            telemetry.addData("Shooter PIDF", "P %.2f  I %.3f  F pollen %.2f, nectar %.2f",
                    shooterPidf.p, shooterPidf.i, shooterPidf.f, nectarF);
            telemetry.addData("Shooter D-pad", "%s (gamepad 2 B to change)",
                    shooterSetting.label);
            telemetry.addData("Shooter Spin-up", hardware.shotControl.describeSpinUp());
            if ((shooterSetting == ShooterSetting.POLLEN_F
                    || shooterSetting == ShooterSetting.NECTAR_F) && shooter.getRpm() > 0) {
                telemetry.addData("Shooter F at this speed", "%.2f (right only at full power)",
                        Shooter.fullPowerF(shooter.getRpm()));
            }
        } else {
            telemetry.addData("Shooter", "not found -- shooter controls disabled");
        }
        telemetry.addData("Gate Servos", "pollen at %s, nectar at %s (gamepad 2 A + d-pad to move)",
                hardware.gates.pollen.describeServo(), hardware.gates.nectar.describeServo());
        telemetry.addData("Flower Plower", "%s%s", hardware.flowerPlower.describe(),
                FlowerPlower.MOVES_ENABLED ? " (gamepad 2 hold X for down)" : "");
        addPoseTelemetry();
        addAimTelemetry();

        if (logLevel.isDebug()) {
            List<DcMotorEx> motors = drivetrain.getMotors();
            telemetry.addData("Front Left Power", motors.get(0).getPower());
            telemetry.addData("Front Right Power", motors.get(2).getPower());
            telemetry.addData("Rear Left Power", motors.get(1).getPower());
            telemetry.addData("Rear Right Power", motors.get(3).getPower());

            telemetry.addData("gamepad1 LeftStick Y (-drive)", gamepad1.left_stick_y);
            telemetry.addData("gamepad1 LeftStick X (strafe)", gamepad1.left_stick_x);
            telemetry.addData("gamepad1 RightTrigger (turn)", gamepad1.right_trigger);
            telemetry.addData("gamepad1 LeftTrigger (-turn)", gamepad1.left_trigger);
        }

        telemetry.addLine();
        telemetry.addData("Stick Drive", !driverViewDrive
                ? "robot's front (Start + left trigger to switch)"
                : "driver's view (Start + left trigger to switch)");
        logLevel.addTelemetry(telemetry);
        telemetry.update();
    }
}
