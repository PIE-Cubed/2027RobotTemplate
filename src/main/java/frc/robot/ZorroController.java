package frc.robot;

import java.util.Objects;

import org.wpilib.driverstation.DriverStation;
import org.wpilib.driverstation.GenericHID;
import org.wpilib.driverstation.HIDDevice;
import org.wpilib.event.BooleanEvent;
import org.wpilib.event.EventLoop;
import org.wpilib.util.UsageReporting;

public class ZorroController implements HIDDevice {
    private GenericHID hidDevice;

    public ZorroController(final int zorroPort) {
        this(DriverStation.getGenericHID(zorroPort));
    }

    public ZorroController(final GenericHID hid) {
        hidDevice = Objects.requireNonNull(hid, "Provided HID object cannot be null");
        UsageReporting.reportUsage("HID", hid.getPort(), "ZorroController");
    }

    @Override
    public GenericHID getHID() {
        return hidDevice;
    }

    public int getPort() {
        return hidDevice.getPort();
    }

    public boolean isConnected() {
        return hidDevice.isConnected();
    }

    // Zorro joystick axis
    public enum Axis {
        kRightX(0, "RightStickXAxis"),
        kRightY(1, "RightStickYAxis"),
        // Spend time reevaluating joysticks
        //kLeftDial(2, "LeftDial"),
        //kRightDial(3, "RightDial"),
        kLeftX(3, "LeftStickXAxis"),
        kLeftY(2, "LeftStickYAxis"),
        kE(4, "2PosSwitchE"),
        kF(5, "2PosSwitchF"),
        kB(7, "3PosSwitchB"),
        kC(6, "3PosSwitchC");

        public final int value;
        private final String name;

        Axis(int value, String name) {
            this.value = value;
            this.name = name;
        }

        @Override
        public String toString() {
            return name;
        }
    }

    // Zorro buttons
    public enum Button {
        kA(1, "ShoulderButtonA"),
        kD(2, "ShoulderButtonD"),

        kG(3, "BackPaddleG"),
        kH(4, "BackPaddleH"),

        kEUp(5, "2PosEUp"),
        kEDown(4, "2PosEDown"),

        kFUp(12, "2PosFUp"),
        kFDown(13, "2PosFDown"),

        kBUp(3, "3PosBUp"),
        kBMid(999, "3PosBMid"),
        kBDown(99, "3PosBDown"),

        kCUp(10, "3PosCUp"),
        kCMid(9, "3PosCMid"),
        kCDown(8, "3PosCDown");

        public final int value;
        private final String name;

        Button(int value, String name) {
            this.value = value;
            this.name = name;
        }

        @Override
        public String toString() {
            return name;
        }
    }

    /*public static int ZorroLeftXAxis = 0;
    public static int ZorroLeftYAxis = 1;

    public static int ZorroLeftDial = 2;
    public static int ZorroRightDial = 3;

    public static int ZorroRightXAxis = 4;
    public static int ZorroRightYAxis = 5;

    public static int ZorroA = 6;
    public static int ZorroD = 13;
    public static int ZorroG = 7;
    public static int ZorroH = 14;

    public static int ZorroEUp = 5;
    public static int ZorroEDown = 4;

    public static int ZorroFUp = 12;
    public static int ZorroFDown = 11;

    public static int ZorroBUp = 3;
    public static int ZorroBMid = 2;
    public static int ZorroBDown = 1;

    public static int ZorroCUp = 10;
    public static int ZorroCMid = 9;
    public static int ZorroCDown = 8;*/

    // Zorro Controls

    public double getLeftX() {
        return hidDevice.getRawAxis(Axis.kLeftX.value);
    }

    public double getRightX() {
        return hidDevice.getRawAxis(Axis.kRightX.value);
    }

    public double getLeftY() {
        return hidDevice.getRawAxis(Axis.kLeftY.value);
    }

    public double getRightY() {
        return hidDevice.getRawAxis(Axis.kRightY.value);
    }

    /*public double getLeftDial() {
        return hidDevice.getRawAxis(Axis.kLeftDial.value);
    }

    public double getRightDial() {
        return hidDevice.getRawAxis(Axis.kRightDial.value);
    }*/

    // A Button
    public boolean getAButton() {
        return hidDevice.getRawButton(Button.kA.value);
    }

    public boolean getAButtonPressed() {
        return hidDevice.getRawButtonPressed(Button.kA.value);
    }

    public boolean getAButtonReleased() {
        return hidDevice.getRawButtonReleased(Button.kA.value);
    }

    @SuppressWarnings("MethodName")
    public BooleanEvent a(EventLoop loop) {
        return new BooleanEvent(loop, this::getAButton);
    }

    // D Button
    public boolean getDButton() {
        return hidDevice.getRawButton(Button.kD.value);
    }

    public boolean getDButtonPressed() {
        return hidDevice.getRawButtonPressed(Button.kD.value);
    }

    public boolean getDButtonReleased() {
        return hidDevice.getRawButtonReleased(Button.kD.value);
    }

    @SuppressWarnings("MethodName")
    public BooleanEvent d(EventLoop loop) {
        return new BooleanEvent(loop, this::getDButton);
    }

    // G Button
    public boolean getGButton() {
        return hidDevice.getRawButton(Button.kG.value);
    }

    public boolean getGButtonPressed() {
        return hidDevice.getRawButtonPressed(Button.kG.value);
    }

    public boolean getGButtonReleased() {
        return hidDevice.getRawButtonReleased(Button.kG.value);
    }

    @SuppressWarnings("MethodName")
    public BooleanEvent g(EventLoop loop) {
        return new BooleanEvent(loop, this::getGButton);
    }

    // H Button
    public boolean getHButton() {
        return hidDevice.getRawButton(Button.kH.value);
    }

    public boolean getHButtonPressed() {
        return hidDevice.getRawButtonPressed(Button.kH.value);
    }

    public boolean getHButtonReleased() {
        return hidDevice.getRawButtonReleased(Button.kH.value);
    }

    @SuppressWarnings("MethodName")
    public BooleanEvent h(EventLoop loop) {
        return new BooleanEvent(loop, this::getHButton);
    }

    // E switch/axis
    // Up = 1, Down = -1
    public boolean getETwoPosSwitch() {
        if (hidDevice.getRawAxis(Axis.kE.value) == -1) {
            return false;
        }
        return true;
    }

    // F Switch/axis
    // Up = true (1), Down = false (-1)
    public boolean getFTwoPosSwitch() {
        if (hidDevice.getRawAxis(Axis.kF.value) == -1) {
            return false;
        }
        return true;
    }

    // B tri-state switch/axis
    // Up = (1), Down = (-1), Center = (0)
    public double getBThreePosSwitch() {
        return hidDevice.getRawAxis(Axis.kB.value);
    }

    // C tri-state switch/axis
    // Up = (1), Down = (-1), Center = (0)
    public double getCThreePosSwitch() {
        return hidDevice.getRawAxis(Axis.kC.value);
    }
}
