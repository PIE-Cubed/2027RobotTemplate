// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.util;

import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;

/** Add your docs here. */
public class ConvertedRelativeEncoder {
    private RelativeEncoder encoder;
    private double positionConversionFactor = 1;
    private double velocityConversionFactor = 1;

    public ConvertedRelativeEncoder(RelativeEncoder encoder) {
        this.encoder = encoder;
    }

    public double getPosition() {
        return encoder.getPosition().get() * positionConversionFactor;
    }

    public double getVelocity() {
        return encoder.getVelocity().get() * velocityConversionFactor;
    }

    public ConvertedRelativeEncoder withPositionConversionFactor(double factor) {
        positionConversionFactor = factor;
        return this;
    }

    public ConvertedRelativeEncoder withVelocityConversionFactor(double factor) {
        velocityConversionFactor = factor;
        return this;
    }

    public REVLibError setPosition(double position) {
        return encoder.setPosition(position);
    }
}