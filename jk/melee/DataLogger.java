package jk.melee;

import java.io.*;
import java.util.*;
import robocode.*;

/**
 * DataLogger - Logs Neuromancer's state and decisions for imitation learning
 * 
 * Features logged per tick:
 * - 64 input features (self state, enemy states, temporal history, danger signals)
 * - 5 output features (movement, gun, radar commands)
 * 
 * Handles temporal buffering (t-1, t-2) and zero-padding for missing data.
 */
public class DataLogger {
    
    // Configuration constants
    private static final int NUM_ENEMY_SLOTS = 5;
    private static final int NUM_TEMPORAL_ENEMIES = 3; // Only top 3 enemies get history
    private static final int HISTORY_DEPTH = 3; // Keep t-0, t-1, t-2
    private static final int FLUSH_INTERVAL = 100; // Flush every N ticks
    
    // File handling
    private BufferedWriter writer;
    private String filename;
    private File logFile;
    private int ticksSinceFlush = 0;
    
    // Reference to bot
    private AdvancedRobot bot;
    
    // Temporal history buffer
    private ArrayDeque<TickSnapshot> history;
    
    // Battle metadata
    private long battleId;
    private double battlefieldWidth;
    private double battlefieldHeight;
    
    /**
     * Constructor
     */
    public DataLogger(AdvancedRobot bot) {
        this.bot = bot;
        this.history = new ArrayDeque<>(HISTORY_DEPTH);
        this.battleId = System.currentTimeMillis();
    }
    
    /**
     * Open the log file for writing (append mode)
     */
    public void open(double bfWidth, double bfHeight) throws IOException {
        this.battlefieldWidth = bfWidth;
        this.battlefieldHeight = bfHeight;
        
        // Try multiple locations in order of preference
        File[] tryLocations = new File[] {
            new File("C:/robocode/neuromancer_data.csv"),
            new File("C:/neuromancer_data.csv"),
            new File(System.getProperty("user.home"), "neuromancer_data.csv"),
            new File(System.getProperty("java.io.tmpdir"), "neuromancer_data.csv"),
            new File("neuromancer_data.csv") // Current directory
        };
        
        IOException lastException = null;
        
        for (File tryFile : tryLocations) {
            try {
                // Try to create parent directories
                if (tryFile.getParentFile() != null) {
                    tryFile.getParentFile().mkdirs();
                }
                
                // Try to write
                boolean fileExists = tryFile.exists();
                writer = new BufferedWriter(new FileWriter(tryFile, true)); // append mode
                logFile = tryFile;
                
                // Write header only if file is new
                if (!fileExists) {
                    writeHeader();
                }
                
                System.out.println("========================================");
                System.out.println("DataLogger SUCCESS!");
                System.out.println("File: " + logFile.getAbsolutePath());
                System.out.println("========================================");
                return; // Success!
                
            } catch (IOException e) {
                lastException = e;
                System.out.println("Failed to write to: " + tryFile.getAbsolutePath() + " - " + e.getMessage());
            }
        }
        
        // If we get here, all locations failed
        System.err.println("========================================");
        System.err.println("DataLogger FAILED - Could not write to any location!");
        System.err.println("========================================");
        if (lastException != null) {
            throw lastException;
        }
    }
    
    /**
     * Write CSV header
     */
    private void writeHeader() throws IOException {
        StringBuilder header = new StringBuilder();
        
        // Metadata
        header.append("battleId,round,time,");
        
        // Global
        header.append("numEnemiesAlive,");
        
        // Self current (6)
        header.append("selfX,selfY,selfHeading,selfVelocity,selfEnergy,selfGunHeat,");
        
        // Self context (1)
        header.append("selfDistToNearest,");
        
        // Self history (6)
        header.append("selfX_t1,selfY_t1,selfVel_t1,");
        header.append("selfX_t2,selfY_t2,selfVel_t2,");
        
        // Enemies current (5 slots × 6 features = 30)
        for (int i = 0; i < NUM_ENEMY_SLOTS; i++) {
            header.append(String.format("enemy%d_exists,enemy%d_x,enemy%d_y,enemy%d_heading,enemy%d_velocity,enemy%d_energy,",
                i, i, i, i, i, i));
        }
        
        // Enemy history (3 slots × 6 features = 18)
        for (int i = 0; i < NUM_TEMPORAL_ENEMIES; i++) {
            header.append(String.format("enemy%d_exists_t1,enemy%d_x_t1,enemy%d_y_t1,enemy%d_heading_t1,enemy%d_velocity_t1,enemy%d_energy_t1,",
                i, i, i, i, i, i));
        }
        
        // Danger signals (2)
        header.append("chosenEnemyDanger,chosenWaveDanger,");
        
        // Outputs (5)
        header.append("move_turn,move_ahead,gun_turn,gun_firePower,radar_turn");
        
        header.append("\n");
        writer.write(header.toString());
        writer.flush();
    }
    
    /**
     * Log a single tick of data
     */
    public void logTick(double[] inputs, double[] outputs) {
        try {
            // Create snapshot of current state for temporal buffer
            TickSnapshot current = createSnapshotFromInputs(inputs);
            history.addFirst(current);
            if (history.size() > HISTORY_DEPTH) {
                history.removeLast();
            }
            
            // Write the data line
            writeLine(inputs, outputs);
            
            // Periodic flush
            ticksSinceFlush++;
            if (ticksSinceFlush >= FLUSH_INTERVAL) {
                writer.flush();
                ticksSinceFlush = 0;
            }
            
        } catch (IOException e) {
            System.err.println("Error logging tick: " + e.getMessage());
            e.printStackTrace();
        }
    }
    
    /**
     * Write one line of CSV data
     */
    private void writeLine(double[] inputs, double[] outputs) throws IOException {
        StringBuilder line = new StringBuilder();
        
        // Metadata
        line.append(battleId).append(",");
        line.append((int)bot.getRoundNum()).append(",");
        line.append((int)bot.getTime()).append(",");
        
        // All inputs
        for (int i = 0; i < inputs.length; i++) {
            line.append(inputs[i]);
            line.append(",");
        }
        
        // All outputs (no trailing comma on last one)
        for (int i = 0; i < outputs.length; i++) {
            line.append(outputs[i]);
            if (i < outputs.length - 1) {
                line.append(",");
            }
        }
        
        line.append("\n");
        writer.write(line.toString());
    }
    
    /**
     * Create snapshot from input array for temporal buffering
     */
    private TickSnapshot createSnapshotFromInputs(double[] inputs) {
        TickSnapshot snap = new TickSnapshot();
        
        // Extract self state (indices 1-6, after numEnemiesAlive at 0)
        snap.selfX = inputs[1];
        snap.selfY = inputs[2];
        snap.selfVelocity = inputs[4];
        
        // Extract enemy states (start at index 13, after self + self context + self history)
        int idx = 13;
        for (int i = 0; i < NUM_ENEMY_SLOTS; i++) {
            snap.enemies[i].exists = inputs[idx++] > 0.5;
            snap.enemies[i].x = inputs[idx++];
            snap.enemies[i].y = inputs[idx++];
            snap.enemies[i].heading = inputs[idx++];
            snap.enemies[i].velocity = inputs[idx++];
            snap.enemies[i].energy = inputs[idx++];
        }
        
        return snap;
    }
    
    /**
     * Get self X position from t ticks ago (0 = current, 1 = previous, 2 = 2 ticks ago)
     */
    public double getSelfX(int ticksAgo) {
        if (ticksAgo < 0 || ticksAgo >= history.size()) return 0;
        return history.toArray(new TickSnapshot[0])[ticksAgo].selfX;
    }
    
    /**
     * Get self Y position from t ticks ago
     */
    public double getSelfY(int ticksAgo) {
        if (ticksAgo < 0 || ticksAgo >= history.size()) return 0;
        return history.toArray(new TickSnapshot[0])[ticksAgo].selfY;
    }
    
    /**
     * Get self velocity from t ticks ago
     */
    public double getSelfVelocity(int ticksAgo) {
        if (ticksAgo < 0 || ticksAgo >= history.size()) return 0;
        return history.toArray(new TickSnapshot[0])[ticksAgo].selfVelocity;
    }
    
    /**
     * Get enemy state from t ticks ago
     */
    public EnemySnapshot getEnemySnapshot(int slotIndex, int ticksAgo) {
        if (ticksAgo < 0 || ticksAgo >= history.size()) {
            return new EnemySnapshot(); // Returns all zeros
        }
        if (slotIndex < 0 || slotIndex >= NUM_ENEMY_SLOTS) {
            return new EnemySnapshot();
        }
        return history.toArray(new TickSnapshot[0])[ticksAgo].enemies[slotIndex];
    }
    
    /**
     * Close the log file
     */
    public void close() {
        try {
            if (writer != null) {
                writer.flush();
                writer.close();
                System.out.println("DataLogger closed: " + logFile.getAbsolutePath());
            }
        } catch (IOException e) {
            System.err.println("Error closing DataLogger: " + e.getMessage());
        }
    }
    
    /**
     * Snapshot of bot state for one tick (for temporal buffering)
     */
    private class TickSnapshot {
        double selfX = 0;
        double selfY = 0;
        double selfVelocity = 0;
        
        EnemySnapshot[] enemies = new EnemySnapshot[NUM_ENEMY_SLOTS];
        
        TickSnapshot() {
            for (int i = 0; i < NUM_ENEMY_SLOTS; i++) {
                enemies[i] = new EnemySnapshot();
            }
        }
    }
    
    /**
     * Snapshot of one enemy's state
     */
    public class EnemySnapshot {
        public boolean exists = false;
        public double x = 0;
        public double y = 0;
        public double heading = 0;
        public double velocity = 0;
        public double energy = 0;
    }
    
    // ============================================================================
    // TEST CODE - Uncomment to test file creation
    // ============================================================================
    
    /*
    public static void main(String[] args) {
        System.out.println("=== DataLogger Test ===");
        
        try {
            // Create a dummy bot (null is fine for testing file creation)
            DataLogger logger = new DataLogger(null) {
                // Override bot references for testing
                public long getRoundNum() { return 0; }
                public long getTime() { return 0; }
            };
            
            // Open file
            logger.open(800, 600);
            System.out.println("File opened successfully!");
            
            // Create dummy data
            double[] testInputs = new double[64];
            double[] testOutputs = new double[5];
            
            // Fill with test values
            for (int i = 0; i < testInputs.length; i++) {
                testInputs[i] = i * 0.1;
            }
            for (int i = 0; i < testOutputs.length; i++) {
                testOutputs[i] = i * 0.5;
            }
            
            // Log a few ticks
            System.out.println("Writing test data...");
            for (int tick = 0; tick < 5; tick++) {
                testInputs[2] = tick; // Change time field
                logger.logTick(testInputs, testOutputs);
            }
            
            // Close
            logger.close();
            System.out.println("Test complete! Check C:/neuromancer_data.csv");
            
        } catch (Exception e) {
            System.err.println("Test failed: " + e.getMessage());
            e.printStackTrace();
        }
    }
    */
}
