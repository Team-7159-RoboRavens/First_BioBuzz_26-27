package org.firstinspires.ftc.teamcode.Shooter;

import java.io.FileOutputStream;
import java.io.OutputStreamWriter;
import java.io.Writer;
import java.nio.charset.StandardCharsets;
import java.util.Locale;

// Runs on the PC, not the robot: builds ShotCalculator's model RPM table with the settings in the code and writes it
// to ModelRpmTableData.java, so teleop has it at init instead of building it for a few seconds.
// Run tools/gen_model_table.ps1 after changing anything in ShotCalculator or ShotClearanceModel, then upload.
// Arguments: path of ModelRpmTableData.java (or ModelRpmTableDataSweep.java) to write, then "sweep" to build it with
// the SweepShotConfig settings. The class name comes from the file name
public class ModelRpmTableGenerator {
    public static void main(String[] args) throws Exception {
        if (args.length < 1 || args.length > 2) {
            System.out.println("usage: ModelRpmTableGenerator <path to ModelRpmTableData*.java> [sweep]");
            System.exit(1);
        }
        boolean sweep = args.length == 2 && args[1].equals("sweep");
        SweepShotConfig.apply(sweep);
        String className = new java.io.File(args[0]).getName().replace(".java", "");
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
        if (sweep) {
            b.append("// Built with the SweepShotConfig settings\n");
        }
        b.append("public class ").append(className).append(" {\n");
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
        if (sweep) {
            writeHitChanceTable(new java.io.File(new java.io.File(args[0]).getParentFile(), "HitChanceAimData.java"),
                    fingerprint);
        }
    }

    // HitChanceAim's shift table for the sweep settings, next to the RPM table (a few minutes)
    private static void writeHitChanceTable(java.io.File file, String fingerprint) throws Exception {
        long start = System.nanoTime();
        double[][][] t = HitChanceAim.build();
        StringBuilder b = new StringBuilder();
        b.append("package org.firstinspires.ftc.teamcode.Shooter;\n\n");
        b.append("// Made by ModelRpmTableGenerator on the PC (run tools/gen_model_table.ps1), don't edit by hand.\n");
        b.append("// HitChanceAim's shift: [angle][distance] = {RPM to add, heading to add (deg), hit chance before, after}\n");
        b.append("// at HitChanceAim.ANGLES and DISTANCES, with the SweepShotConfig settings and this scatter: launch angle ")
                .append(String.format(Locale.US, "%.1f deg, speed %.1f%%, heading %.1f deg, RPM %.1f\n",
                        HitChanceAim.SD_LAUNCH_DEG, 100 * HitChanceAim.SD_SPEED, HitChanceAim.SD_YAW_DEG,
                        HitChanceAim.SD_RPM));
        b.append("public class HitChanceAimData {\n");
        b.append("    public static final String FINGERPRINT = \"").append(fingerprint).append("\";\n");
        b.append("    public static final double[][][] TABLE = {\n");
        for (int a = 0; a < t.length; a++) {
            b.append(String.format(Locale.US, "        { // %.0f deg\n            ", HitChanceAim.ANGLES[a]));
            for (int d = 0; d < t[a].length; d++) {
                b.append(d == 0 ? "" : d % 4 == 0 ? ",\n            " : ", ").append("{");
                for (int k = 0; k < 4; k++) {
                    double v = t[a][d][k];
                    b.append(k == 0 ? "" : ", ").append(Double.isNaN(v) ? "Double.NaN" : String.format(Locale.US, "%.3f", v));
                }
                b.append("}");
            }
            b.append(a == t.length - 1 ? "\n        }\n" : "\n        },\n");
        }
        b.append("    };\n}\n");
        try (Writer w = new OutputStreamWriter(new FileOutputStream(file), StandardCharsets.UTF_8)) {
            w.write(b.toString());
        }
        System.out.printf(Locale.US, "Wrote %s, %.0f s%n", file, (System.nanoTime() - start) / 1e9);
        for (int a = 0; a < t.length; a++) {
            for (int d = 0; d < t[a].length; d++) {
                System.out.printf(Locale.US, "  %2.0f deg %3.0f in: %+5.1f rpm %+5.1f deg, %4.1f%% -> %4.1f%%%n",
                        HitChanceAim.ANGLES[a], HitChanceAim.DISTANCES[d], t[a][d][0], t[a][d][1],
                        100 * t[a][d][2], 100 * t[a][d][3]);
            }
        }
    }
}
