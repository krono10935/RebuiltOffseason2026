package frc.robot.utils;

import java.util.Optional;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class HubTimingUtil {
    double time;
    enum Shift{
        TRANSITION_SHIFT,
        SHIFT1,
        SHIFT2,
        SHIFT3,
        SHIFT4,
        ENDGAME,
        UNDEFINED
    }
    public Shift checkShift(double time) {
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

    boolean didWin=false;

    public void checkDidWin(){
        Optional<Alliance> oAlliance=DriverStation.getAlliance();
        Alliance alliance = oAlliance.orElse(Alliance.Red);

        if (DriverStation.getGameSpecificMessage().equals("R") && alliance == alliance.Red){
            didWin = true;
        }
        else if (DriverStation.getGameSpecificMessage().equals("B") && alliance == alliance.Blue){
            didWin = true;
        }
        else {didWin = false;}
        
    }
    public boolean checkHubOn(double time){

        Shift currentShift = checkShift(time);
        if (didWin){
            switch (currentShift){
                case TRANSITION_SHIFT: return true;
                case SHIFT2: return true;
                case SHIFT4: return true;
                case ENDGAME: return true;
                
                default: return false;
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
}
