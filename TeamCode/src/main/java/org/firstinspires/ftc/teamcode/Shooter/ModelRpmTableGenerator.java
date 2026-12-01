package org.firstinspires.ftc.teamcode.Shooter;

import java.io.FileOutputStream;
import java.io.OutputStreamWriter;
import java.io.Writer;
import java.nio.charset.StandardCharsets;
import java.util.Locale;

// Runs on the PC, not the robot: builds ShotCalculator's model RPM table with the settings in the code and writes it
// to ModelRpmTableData.java, so teleop has it at init instead of building it for a few seconds.
// Run tools/gen_model_table.ps1 after changing anything in ShotCalculator or ShotClearanceModel, then upload.
// Argument: path of ModelRpmTableData.java to write
public class ModelRpmTableGenerator {
    public static void main(String[] args) throws Exception {
        if (args.length != 1) {
            System.out.println("usage: ModelRpmTableGenerator <path to ModelRpmTableData.java>");
            System.exit(1);
        }
        long start = System.nanoTime();
        ShotCalculator.buildModelTable();
        double[][][][] t = ShotCalculator.getModelTable();
        String fingerprint = ShotCalculator.fingerprint();

        StringBuilder b = new StringBuilder();
        b.append("package org.firstinspires.ftc.teamcode.Shooter;\n\n");
        b.append("// Made by ModelRpmTableGenerator on the PC (run tools/gen_model_table.ps1), don't edit by hand.\n");
        b.append("// [angle][side][distance] = {shot distance in, rpm} at ShotCalculator.MODEL_TABLE_ANGLES and ")
                .append("MODEL_TABLE_DISTANCES.\n");
        b.append("// The robot only uses it if FINGERPRINT matches its settings, otherwise it builds its own\n");
        b.append("public class ModelRpmTableData {\n");
        b.append("    public static final String FINGERPRINT = \"").append(fingerprint).append("\";\n");
        b.append("    public static final double[][][][] TABLE = {\n");
        for (int a = 0; a < t.length; a++) {
            b.append(String.format(Locale.US, "        { // %.0f deg\n", ShotCalculator.MODEL_TABLE_ANGLES[a]));
            for (int s = 0; s < t[a].length; s++) {
                b.append("            {");
                for (int d = 0; d < t[a][s].length; d++) {
                    double dist = t[a][s][d][0], rpm = t[a][s][d][1];
                    b.append(d == 0 ? "" : ", ").append("{")
                            .append(Double.isNaN(dist) ? "Double.NaN" : String.format(Locale.US, "%.4f", dist))
                            .append(", ")
                            .append(Double.isNaN(rpm) ? "Double.NaN" : String.format(Locale.US, "%.4f", rpm))
                            .append("}");
                }
                b.append(s == t[a].length - 1 ? "}\n" : "},\n");
            }
            b.append(a == t.length - 1 ? "        }\n" : "        },\n");
        }
        b.append("    };\n}\n");

        try (Writer w = new OutputStreamWriter(new FileOutputStream(args[0]), StandardCharsets.UTF_8)) {
            w.write(b.toString());
        }
        System.out.printf(Locale.US, "Wrote %s: %d angles x %d distances, fingerprint %s, %.0f ms%n", args[0],
                t.length, t.length > 0 ? t[0][0].length : 0, fingerprint, (System.nanoTime() - start) / 1e6);
    }
}
