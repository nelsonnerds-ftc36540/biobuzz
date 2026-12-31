package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Dpad up/down: pick a question. Dpad left/right: change its answer.
 * Call update() in init_loop() and apply() in start().
 */
public class MenuSelector {
    private final Telemetry telemetry;
    private final MenuChoice<?>[] choices;
    private int row = 0;
    private boolean firstUpdate = true;

    public MenuSelector(Telemetry telemetry, MenuChoice<?>... choices) {
        if (choices.length == 0) {
            throw new IllegalArgumentException("Menu needs at least one choice");
        }
        this.telemetry = telemetry;
        this.choices = choices;
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
    }

    public void update(Gamepad gamepad) {
        boolean left = gamepad.dpadLeftWasPressed();
        boolean right = gamepad.dpadRightWasPressed();
        boolean up = gamepad.dpadUpWasPressed();
        boolean down = gamepad.dpadDownWasPressed();

        if (firstUpdate) {
            firstUpdate = false; // ignore presses from before the menu appeared
        } else {
            if (up) row = (row + choices.length - 1) % choices.length;
            if (down) row = (row + 1) % choices.length;
            if (right) choices[row].next();
            if (left) choices[row].previous();
        }

        for (int i = 0; i < choices.length; i++) {
            telemetry.addLine((i == row ? "> " : "  ") + choices[i].text());
        }
        telemetry.addLine();
        telemetry.addLine("Up/down: question. Left/right: answer.");
        telemetry.update();
    }

    /** Runs every question's instruction with its highlighted answer. */
    public void apply() {
        for (MenuChoice<?> choice : choices) {
            choice.apply();
        }
    }
}