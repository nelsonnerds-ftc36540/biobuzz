package org.firstinspires.ftc.teamcode;

import java.util.function.Consumer;

/** One question: a name, what to do with the answer, and the possible answers. */
public class MenuChoice<T> {
    private final String name;
    private final Consumer<T> action;
    private final T[] options;
    private int index = 0; // first option is highlighted at the start

    @SafeVarargs
    public MenuChoice(String name, Consumer<T> action, T... options) {
        if (options.length == 0) {
            throw new IllegalArgumentException(name + " needs at least one option");
        }
        this.name = name;
        this.action = action;
        this.options = options;
    }

    void next() {
        index = (index + 1) % options.length;
    }

    void previous() {
        index = (index + options.length - 1) % options.length;
    }

    /** Hands the highlighted option to the instruction. */
    void apply() {
        action.accept(options[index]);
    }

    String text() {
        return name + ": " + options[index];
    }
}