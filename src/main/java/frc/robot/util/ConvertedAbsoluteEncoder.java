// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.util;

import com.revrobotics.spark.SparkAbsoluteEncoder;

/** Add your docs here. */
public class ConvertedAbsoluteEncoder {
    private SparkAbsoluteEncoder encoder;
    private double positionConversionFactor = 1;
    private double velocityConversionFactor = 1;

    public ConvertedAbsoluteEncoder(SparkAbsoluteEncoder encoder) {
        this.encoder = encoder;
    }

    public double getPosition() {
        return encoder.getPosition().get() * positionConversionFactor;
    }

    public double getVelocity() {
        return encoder.getVelocity().get() * velocityConversionFactor;
    }

    public ConvertedAbsoluteEncoder withPositionConversionFactor(double factor) {
        positionConversionFactor = factor;
        return this;
    }

    public ConvertedAbsoluteEncoder withVelocityConversionFactor(double factor) {
        velocityConversionFactor = factor;
        return this;
    }
}