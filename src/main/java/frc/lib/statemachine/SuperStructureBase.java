// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.lib.statemachine;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.ProxyCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.lib.statemachine.StateMachine.State;
import frc.lib.statemachine.StateMachine.StateName;
import frc.robot.Constants;

public abstract class SuperStructureBase extends SubsystemBase {
    
    public static class SuperMode extends StateName {
        public SuperMode(String stateName) {
            super(stateName);
        }
    }
    
    // All registered states of the SuperStructure
    private final List<State> registeredStates;

    // The actual statemachine command
    private final StateMachine statemachine;

    protected SuperStructureBase(Supplier<Command> disabledAllCommand) {
        statemachine = new StateMachine("SuperStructure");

        registeredStates = new ArrayList<>();

        statemachine.setInitialState(
            registerState(
                new ProxyCommand(disabledAllCommand), 
                Constants.IDLE_STATE_NAME
            )
        );
    }

    /**
     * Initialize and register a state to the superstructure statemachine.
     * @param cmd The command of the State.
     * @param stateName The name of the State which you are registering.
     * @return The state that has just been initialized and registered.
     */
    protected State registerState(Command cmd, SuperMode stateName) {
        var state = statemachine.addState(cmd, stateName);
        registeredStates.add(state);
        return state;
    }

    /**
     * Adds a transition from every state other than the current state to the current state.
     * @param to The state being switched to.
     * @param trigger The trigger for the state transition.
     */
    protected void switchFromAnyOtherThanMyself(State to, Trigger trigger){
        registeredStates.forEach((from) -> {if (from != to) from.switchTo(to).when(trigger);});
    }

    /**
     * Add a binding of a state to a trigger.
     * @param to The state to activate on the trigger activation.
     * @param binding The trigger which trigger's the state.
     */
    protected void bindWhileTrue(State to, Trigger binding){
        switchFromAnyOtherThanMyself(to, binding);
    }

    protected void bindWhileFalse(State to, Trigger binding){
        switchFromAnyOtherThanMyself(to, binding.negate());
    }

    protected void bindToggleTrue(State to, Trigger binding) {
        final boolean[] toggle = { false };
        final boolean[] last = { binding.getAsBoolean() };

        Trigger toggleTrigger = new Trigger(() -> {
            boolean now = binding.getAsBoolean();
            if (now && !last[0]) {
                toggle[0] = !toggle[0];
            }
            last[0] = now;
            return toggle[0];
        });

        bindWhileTrue(to, toggleTrigger);
    }

    /**
     * Get the Command to execute the statemachine.
     * @return The command which holds the statemachine.
     */
    public Command getCommand(){
        return statemachine;
    }

    protected State getRegisteredState(SuperMode stateName){
        return statemachine.getState(stateName);
    }

    protected void setInitialState(SuperMode stateName) {
        statemachine.setInitialState(
                statemachine.getState(stateName)
        );
    }
}


