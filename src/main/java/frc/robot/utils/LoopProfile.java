package frc.robot.utils;

import java.lang.management.ManagementFactory;
import org.littletonrobotics.junction.Logger;
import org.wpilib.system.RobotController;

public final class LoopProfile {
    private static int epoch;
    private static long nextHealth;
    private final double[] window = new double[50];
    private int position, count, generation;
    private long samples, overruns;
    private double sum, mean, peak;
    private double budget = 20;
    private String path;

    public static void resetAll() { epoch++; }

    public void setBudgetMs(double ms) {
        if (!Double.isFinite(ms) || ms <= 0) throw new IllegalArgumentException("Invalid loop budget");
        budget = ms;
    }

    public void sample(String name, long start) {
        double elapsed = (System.nanoTime() - start) * 1e-6;
        if (generation != epoch || path == null) {
            generation = epoch;
            position = count = 0;
            samples = overruns = 0;
            mean = sum = peak = 0;
            java.util.Arrays.fill(window, 0);
            path = "SystemStatus/Periodic/" + name;
        }
        sum += elapsed - window[position];
        window[position] = elapsed;
        position = (position + 1) % window.length;
        count = Math.min(count + 1, window.length);
        mean += (elapsed - mean) / ++samples;
        peak = Math.max(peak, elapsed);
        if (elapsed > budget) overruns++;
        Logger.recordOutput(path + "/LastMS", elapsed);
        Logger.recordOutput(path + "/AvgMS", mean);
        Logger.recordOutput(path + "/MaxMS", peak);
        Logger.recordOutput(path + "/RollingMS", sum / count);
        Logger.recordOutput(path + "/Samples", samples);
        Logger.recordOutput(path + "/Overruns", overruns);
        Logger.recordOutput(path + "/BudgetMS", budget);
    }

    public static long phase(String name, long start) {
        long now = System.nanoTime();
        Logger.recordOutput("SystemStatus/Periodic/" + name + "MS", (now - start) * 1e-6);
        return System.nanoTime();
    }

    public static void health(boolean real) {
        long now = System.nanoTime();
        if (nextHealth != 0 && now - nextHealth < 0) return;
        nextHealth = now + 1_000_000_000L;
        if (real) Logger.recordOutput("SystemStatus/CPU_C", RobotController.getCPUTemp());
        Logger.recordOutput("SystemStatus/AvailableProcessors", Runtime.getRuntime().availableProcessors());
        Logger.recordOutput("SystemStatus/JVMThreads", ManagementFactory.getThreadMXBean().getThreadCount());
        long gc = 0;
        for (var bean : ManagementFactory.getGarbageCollectorMXBeans()) gc += Math.max(0, bean.getCollectionTime());
        Logger.recordOutput("SystemStatus/GCElapsedMS", gc);
        if (ManagementFactory.getOperatingSystemMXBean() instanceof com.sun.management.OperatingSystemMXBean os) {
            double cpu = os.getProcessCpuLoad();
            if (cpu >= 0) Logger.recordOutput("SystemStatus/ProcessCPUPercent", 100 * cpu);
        }
    }
}
