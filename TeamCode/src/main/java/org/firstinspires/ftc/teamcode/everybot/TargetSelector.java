package org.firstinspires.ftc.teamcode.everybot;

import com.qualcomm.robotcore.hardware.Gamepad;

/**
 * Picks one of the four FieldTargets with the D-pad:
 *   UP    = red alliance        DOWN  = blue alliance
 *   LEFT  = that color's left   RIGHT = that color's right
 */
public class TargetSelector {

    public enum Alliance { RED, BLUE }
    public enum Side { LEFT, RIGHT }

    private Alliance alliance;
    private Side side;
    private boolean prevUp, prevDown, prevLeft, prevRight;

    public TargetSelector(Alliance startAlliance, Side startSide) {
        alliance = startAlliance;
        side = startSide;
    }

    /** Call every loop. Returns true if the selection changed this loop. */
    public boolean update(Gamepad gamepad) {
        Alliance oldAlliance = alliance;
        Side oldSide = side;

        if (gamepad.dpad_up    && !prevUp)    alliance = Alliance.RED;
        if (gamepad.dpad_down  && !prevDown)  alliance = Alliance.BLUE;
        if (gamepad.dpad_left  && !prevLeft)  side = Side.LEFT;
        if (gamepad.dpad_right && !prevRight) side = Side.RIGHT;

        prevUp = gamepad.dpad_up;
        prevDown = gamepad.dpad_down;
        prevLeft = gamepad.dpad_left;
        prevRight = gamepad.dpad_right;

        return alliance != oldAlliance || side != oldSide;
    }

    public AlignTarget current() {
        if (alliance == Alliance.RED) {
            return side == Side.LEFT ? FieldTargets.RED_LEFT : FieldTargets.RED_RIGHT;
        } else {
            return side == Side.LEFT ? FieldTargets.BLUE_LEFT : FieldTargets.BLUE_RIGHT;
        }
    }

    public Alliance getAlliance() { return alliance; }
    public Side getSide() { return side; }
}
