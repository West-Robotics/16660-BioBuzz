package org.firstinspires.ftc.teamcode.nativeapi;

import static org.junit.Assert.assertThrows;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.robocol.TelemetryMessage;
import java.util.ArrayList;
import java.util.List;
import java.util.UnknownFormatConversionException;
import org.firstinspires.ftc.robotcore.internal.opmode.TelemetryImpl;
import org.junit.Test;

public class TelemetryCompositionTest {
    private static final class ExposedTelemetry extends TelemetryImpl {
        private ExposedTelemetry() {
            super(new OpMode() {
                @Override
                public void init() {}

                @Override
                public void loop() {}
            });
        }

        private List<String> composedLines() {
            TelemetryMessage message = new TelemetryMessage();
            saveToTransmitter(true, message);
            return new ArrayList<>(message.getDataStrings().values());
        }
    }

    @Test
    public void explicitFormatStringReproducesSecondFormatCrash() {
        ExposedTelemetry telemetry = new ExposedTelemetry();
        telemetry.addData("CPU / heap MB", "50% | J 12 N 7.0", new Object[0]);
        assertThrows(UnknownFormatConversionException.class, telemetry::composedLines);
    }

    @Test
    public void nativeTextComposesPercentWithoutThrowing() {
        ExposedTelemetry telemetry = new ExposedTelemetry();
        String value = "50% | J 12 N 7.0";
        RustLinearOpMode.addText(telemetry, "CPU / heap MB", value);
        assertTrue(telemetry.composedLines().stream().anyMatch(line -> line.contains(value)));
    }

    @Test
    public void formattedValueStillUsesIntentionalFormatting() {
        ExposedTelemetry telemetry = new ExposedTelemetry();
        telemetry.addData("distance", "%.0f cm", 12.0);
        assertTrue(telemetry.composedLines().stream().anyMatch(line -> line.contains("12 cm")));
    }
}
