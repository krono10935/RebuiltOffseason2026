package frc.robot.utils;

import java.util.Optional;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;

public class HubTimingUtil {
    private final static HubTimingUtil INSTANCE = new HubTimingUtil();

    public static HubTimingUtil getInstance() {
        return INSTANCE;
    }

    double time;
    public enum Shift {
        TRANSITION_SHIFT(140, 130),
        SHIFT1(130, 105),
        SHIFT2(105, 80),
        SHIFT3(80, 55),
        SHIFT4(55, 30),
        ENDGAME(30, 0),
        UNDEFINED(-1,-1);

        public final double start;
        public final double end;

        Shift(double start, double end) {
            this.start = start;
            this.end = end;
        }
    }
    public Shift checkShift(double time) {
        Logger.recordOutput("Shift/time", time);
        if (130<time && time<140){
            return Shift.TRANSITION_SHIFT;
        }
        else if (105<time && time<130){
            return Shift.SHIFT1;
        }
        else if (80<time && time<105){
            return Shift.SHIFT2;
        }
        else if (55<time && time<80){
            return Shift.SHIFT3;
        }
        else if (30<time && time<55){
            return Shift.SHIFT4;
        }
        else if (0<time && time<30){
            return Shift.ENDGAME;
        }
        else {
            return Shift.UNDEFINED;
        }

    }

    public double getRemainingShiftTime(double time) {
        Shift currentShift = checkShift(time);

        return time - currentShift.end;
    }

    private boolean didWin=false;

    public void checkDidWin() {
        Optional<Alliance> oAlliance= DriverStation.getAlliance();
        Alliance alliance = oAlliance.orElse(Alliance.Red);

        if (DriverStation.getGameSpecificMessage().equals("R") && alliance == alliance.Red){
            didWin = true;
        }
        else if (DriverStation.getGameSpecificMessage().equals("B") && alliance == alliance.Blue){
            didWin = true;
        }
        else {didWin = false;}
        
    }

    public boolean getDidWin() {
        return didWin;
    }

    public boolean checkHubOn(double time){
        Shift currentShift = checkShift(time);

        Logger.recordOutput("CurrentShift", currentShift);
        if (didWin){
            switch (currentShift){
                case TRANSITION_SHIFT: return true;
                case SHIFT2: return true;
                case SHIFT4: return true;
                case ENDGAME: return true;
                
                default: return false;
            }
        }
        else {
            switch (currentShift){
                case TRANSITION_SHIFT: return true;
                case SHIFT1: return true;
                case SHIFT3: return true;
                case ENDGAME: return true;
                
                default: return false;
            }
        }
    }
}

