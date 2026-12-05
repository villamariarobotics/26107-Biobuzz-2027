package org.firstinspires.ftc.teamcode.Subsystem;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.Sorter;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import org.firstinspires.ftc.teamcode.utils.PIDController;
import org.firstinspires.ftc.teamcode.utils.TelemetryUtils;

@Configurable
public class TwoShooterSubsystem {
    //configure the 2 motors
    private DcMotorEx PollenMotor;
    private DcMotorEx NectarMotor;

    //PID for later
    private PIDController velocityPID;

    //constants, need adjustements

    private final double TPerRot = 28;
    private double TargetTPerSec = 0;
    private double rpmPollen = 6000;
    private long StateTransitionTime = 0;
    private boolean LastReadyStatePollen = false;
    private boolean LastReadyStateNectar = false;
    @Sorter(sort = 0) static double kP = 0.005, kI = 0.01, kD = 0.0002, kF = 0.0005;
    @Sorter(sort = 1) static double rpmTolerance = 200;


    public void initialize(com.qualcomm.robotcore.hardware.HardwareMap hwMap) {
        PollenMotor = hwMap.get(DcMotorEx.class, "PollenMotor");
        NectarMotor = hwMap.get(DcMotorEx.class, "NectarMotor");

        PollenMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        PollenMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        PollenMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        NectarMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        NectarMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        NectarMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        velocityPID = new PIDController(kP, kI, kD);
        velocityPID.setOutputMax(1.0);
    }

    // desired RPM --> T/Sec

    public void setRPMPollen(double rpmPollen){
        this.TargetTPerSec = (rpmPollen * TPerRot)/60;
        TelemetryUtils.addData("targetRPM", rpmPollen);
    }
    public void setRPMNectar(double rpmNectar){
        this.TargetTPerSec = (rpmNectar * TPerRot)/60;
        TelemetryUtils.addData("targetRPM", rpmNectar);
    }

    public void runPollen() {//PID stuff for the pollen shooter
        double currentTPerSecPollen = PollenMotor.getVelocity(); // ticks per second

        double feedforward = /*targetTPerSec **/ kF;
        double pidCorrectionPollen = velocityPID.output(TargetTPerSec, currentTPerSecPollen);

        double totalPowerPollen = feedforward + pidCorrectionPollen;

        PollenMotor.setPower(totalPowerPollen);
    }
//grammer is important, wouldve been bad if i realised that its nectar and not nector when i finish coding
    public void runNectar() {//PID stuff for the nectar shooter
        double currentTicksPerSecNectar = NectarMotor.getVelocity(); // ticks per second

        double feedforward = TargetTPerSec * kF;
        double pidCorrectionNectar = velocityPID.output(TargetTPerSec, currentTicksPerSecNectar);

        double totalPowerNectar = feedforward + pidCorrectionNectar;

        NectarMotor.setPower(totalPowerNectar);
    }
    public void setRPM(double rpm) {
        setRPMPollen(rpm);
        setRPMNectar(rpm);
    }

    public void run() {
        runPollen();
        runNectar();
    }

    public void stop() {
        stopPollen();
        stopNectar();
    }

    public double getCurrentRPM() {
        return (getCurrentRPMPollen() + getCurrentRPMNectar()) / 2.0;
    }

    public boolean isReadyToFirePollen() {
        if (TargetTPerSec == 0) return false;
        double currentRPMPollen = getCurrentRPMPollen();
        double targetRPM = (TargetTPerSec * 60.0) / TPerRot;
        return Math.abs(currentRPMPollen - targetRPM) < rpmTolerance;
    }

    public boolean isReadyToFireNectar() {
        if (TargetTPerSec == 0) return false;
        double currentRPMNectar = getCurrentRPMNectar();
        double targetRPM = (TargetTPerSec * 60.0) / TPerRot;
        return Math.abs(currentRPMNectar - targetRPM) < rpmTolerance;
    }

    public boolean isStableReadyToFire() {
        return isReadyToFirePollen() || isReadyToFireNectar();
    }

    public void stopPollen() {
        setRPMPollen(0);
        PollenMotor.setPower(0);
        velocityPID.reset(); // Clear integral sum when stopping
        TelemetryUtils.addData("targetRPMPollen", 0);
    }

    public void stopNectar() {
        setRPMNectar(0);
        NectarMotor.setPower(0);
        velocityPID.reset(); // Clear integral sum when stopping
        TelemetryUtils.addData("targetRPMNectar", 0);
    }

    // Helps to see how close you are to your target in Telemetry
    public double getCurrentRPMPollen() {
        return (PollenMotor.getVelocity() * 60.0) / TPerRot;
    }

    public double getCurrentRPMNectar() {
        return (NectarMotor.getVelocity() * 60.0) / TPerRot;
    }
}