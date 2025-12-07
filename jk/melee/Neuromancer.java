package jk.melee;

import robocode.*;
import java.util.Arrays;
import java.util.Hashtable;
import java.util.Enumeration;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.io.*;
import java.awt.Color;
import java.awt.geom.*;
import jk.melee.gun.MeleeGun;
import jk.melee.surf.MeleeSurf;

public class Neuromancer extends AdvancedRobot{

    public static final boolean MC = false;
    public static final boolean TC = false;

    MeleeSurf move;
    MeleeRadar radar;
    MeleeGun gun;
    DataLogger dataLogger;

    static int[] finishes;
    
    // Battlefield dimensions for normalization
    private double battlefieldWidth;
    private double battlefieldHeight;

    public void run(){
        getDataDirectory(); // avoid being disabled due to skipped turns or machine oddness
        if(finishes == null)
            finishes = new int[getOthers()+1];
        setAdjustRadarForGunTurn(true);
        setAdjustRadarForRobotTurn(true);
        setAdjustGunForRobotTurn(true);

        setColors(new Color(63, 0, 127), Color.YELLOW,  Color.BLACK);
        if(!TC)
            try{
                move = new MeleeSurf(this);
            }
            catch(Exception ex){contain(ex);}
        try{
            radar = new MeleeRadar(this);
        }
        catch(Exception ex){contain(ex);}
        try{
            gun = new MeleeGun(this);
        }
        catch(Exception ex){contain(ex);}

        // Initialize battlefield dimensions
        battlefieldWidth = getBattleFieldWidth();
        battlefieldHeight = getBattleFieldHeight();
        
        // Initialize DataLogger
        dataLogger = new DataLogger(this);
        try {
            dataLogger.open(battlefieldWidth, battlefieldHeight);
        } catch(IOException ex) {
            contain(ex);
        }

        int i = 0;
        while(true){
            if(!TC)
                try{
                    move.onTick();
                }
                catch(Exception ex){contain(ex);}

            try{
                radar.onTick();
            }
            catch(Exception ex){contain(ex);}
            try{
                gun.onTick();
            }
            catch(Exception ex){contain(ex);}
            
            // ============================================================================
            // DATA LOGGING - Collect and log data after all decisions are made
            // ============================================================================
            try {
                double[] inputs = collectInputs();
                double[] outputs = collectOutputs();
                dataLogger.logTick(inputs, outputs);
            } catch(Exception ex) {
                contain(ex);
            }
            // ============================================================================
            
            if(i++ >= 10)
                try {
                    i = 0;
                    Thread.sleep(0, 1);
                } catch (Exception e){}
            execute();
        }
    }
    
    // ============================================================================
    // DATA COLLECTION METHODS
    // ============================================================================
    
    /**
     * Collect all 64 input features for the neural network
     */
    private double[] collectInputs() {
        double[] inputs = new double[64];
        int idx = 0;
        
        // 1. Global (1 feature)
        inputs[idx++] = getOthers();
        
        // 2. Self current state (6 features)
        inputs[idx++] = getX() / battlefieldWidth;
        inputs[idx++] = getY() / battlefieldHeight;
        inputs[idx++] = getHeadingRadians();
        inputs[idx++] = getVelocity();
        inputs[idx++] = getEnergy();
        inputs[idx++] = getGunHeat();
        
        // 3. Self context (1 feature)
        inputs[idx++] = calculateDistToNearestEnemy();
        
        // 4. Self temporal history (6 features)
        inputs[idx++] = dataLogger.getSelfX(1);  // t-1
        inputs[idx++] = dataLogger.getSelfY(1);
        inputs[idx++] = dataLogger.getSelfVelocity(1);
        inputs[idx++] = dataLogger.getSelfX(2);  // t-2
        inputs[idx++] = dataLogger.getSelfY(2);
        inputs[idx++] = dataLogger.getSelfVelocity(2);
        
        // 5. Enemy current states (5 slots × 6 features = 30)
        EnemySlot[] sortedEnemies = getSortedEnemySlots();
        for(int i = 0; i < 5; i++) {
            inputs[idx++] = sortedEnemies[i].exists ? 1.0 : 0.0;
            inputs[idx++] = sortedEnemies[i].x_norm;
            inputs[idx++] = sortedEnemies[i].y_norm;
            inputs[idx++] = sortedEnemies[i].heading;
            inputs[idx++] = sortedEnemies[i].velocity;
            inputs[idx++] = sortedEnemies[i].energy;
        }
        
        // 6. Enemy temporal history (top 3 enemies × 6 features = 18)
        for(int i = 0; i < 3; i++) {
            DataLogger.EnemySnapshot snap = dataLogger.getEnemySnapshot(i, 1); // t-1
            inputs[idx++] = snap.exists ? 1.0 : 0.0;
            inputs[idx++] = snap.x;
            inputs[idx++] = snap.y;
            inputs[idx++] = snap.heading;
            inputs[idx++] = snap.velocity;
            inputs[idx++] = snap.energy;
        }
        
        // 7. Danger signals (2 features)
        if(move != null && !TC) {
            inputs[idx++] = move.lastChosenEnemyDanger;
            inputs[idx++] = move.lastChosenWaveDanger;
        } else {
            inputs[idx++] = 0;
            inputs[idx++] = 0;
        }
        
        return inputs;
    }
    
    /**
     * Collect all 5 output features (what Neuromancer decided to do)
     */
    private double[] collectOutputs() {
        double[] outputs = new double[5];
        
        if(move != null && !TC) {
            outputs[0] = move.lastMoveTurn;
            outputs[1] = move.lastMoveAhead;
        } else {
            outputs[0] = 0;
            outputs[1] = 0;
        }
        
        if(gun != null) {
            outputs[2] = gun.lastGunTurnCmd;
            outputs[3] = gun.lastBulletPowerFired;
        } else {
            outputs[2] = 0;
            outputs[3] = 0;
        }
        
        if(radar != null) {
            outputs[4] = radar.lastRadarTurnCmd;
        } else {
            outputs[4] = 0;
        }
        
        return outputs;
    }
    
    /**
     * Calculate distance to nearest enemy
     */
    private double calculateDistToNearestEnemy() {
        double minDist = Double.POSITIVE_INFINITY;
        Point2D.Double myLocation = new Point2D.Double(getX(), getY());
        
        if(TC || move == null) return 0;
        
        // Check MeleeSurf enemies
        try {
            Enumeration<jk.melee.surf.EnemyInfo> en = MeleeSurf.enemies.elements();
            while(en.hasMoreElements()) {
                jk.melee.surf.EnemyInfo ei = en.nextElement();
                if(ei.name.equals(getName())) continue;
                if(ei.location != null) {
                    double dist = myLocation.distance(ei.location);
                    if(dist < minDist) minDist = dist;
                }
            }
        } catch(Exception e) {}
        
        if(minDist == Double.POSITIVE_INFINITY) return 0;
        return minDist;
    }
    
    /**
     * Get sorted enemy slots (by distance, closest first)
     */
    private EnemySlot[] getSortedEnemySlots() {
        ArrayList<EnemySlot> enemyList = new ArrayList<EnemySlot>();
        Point2D.Double myLocation = new Point2D.Double(getX(), getY());
        
        if(!TC && move != null) {
            try {
                // Collect from MeleeSurf enemies
                Enumeration<jk.melee.surf.EnemyInfo> en = MeleeSurf.enemies.elements();
                while(en.hasMoreElements()) {
                    jk.melee.surf.EnemyInfo ei = en.nextElement();
                    if(ei.name.equals(getName())) continue;
                    if(ei.location == null) continue;
                    
                    EnemySlot slot = new EnemySlot();
                    slot.exists = true;
                    slot.x_norm = ei.location.x / battlefieldWidth;
                    slot.y_norm = ei.location.y / battlefieldHeight;
                    slot.heading = ei.heading;
                    slot.velocity = ei.velocity;
                    slot.energy = ei.energy;
                    slot.distance = myLocation.distance(ei.location);
                    
                    enemyList.add(slot);
                }
            } catch(Exception e) {}
        }
        
        // Sort by distance
        Collections.sort(enemyList, new Comparator<EnemySlot>() {
            public int compare(EnemySlot a, EnemySlot b) {
                return Double.compare(a.distance, b.distance);
            }
        });
        
        // Fill array with 5 slots (pad with empty slots if needed)
        EnemySlot[] slots = new EnemySlot[5];
        for(int i = 0; i < 5; i++) {
            if(i < enemyList.size()) {
                slots[i] = enemyList.get(i);
            } else {
                slots[i] = new EnemySlot(); // empty slot
            }
        }
        
        return slots;
    }
    
    /**
     * Helper class to hold enemy data for one slot
     */
    private class EnemySlot {
        boolean exists = false;
        double x_norm = 0;
        double y_norm = 0;
        double heading = 0;
        double velocity = 0;
        double energy = 0;
        double distance = 0; // for sorting only
    }
    
    // ============================================================================
    // END DATA COLLECTION METHODS
    // ============================================================================
    
    public void onSkippedTurn(SkippedTurnEvent e){
        System.out.println("Skipped turn");
    }

    public void onScannedRobot(ScannedRobotEvent e){
        if(!TC)
            try{
                move.onScannedRobot(e);
            }
            catch(Exception ex){contain(ex);}
        try{
            radar.onScannedRobot(e);
        }
        catch(Exception ex){contain(ex);}
        try{
            gun.onScannedRobot(e);
        }
        catch(Exception ex){contain(ex);}
    }
    public void onRobotDeath(RobotDeathEvent e){
        if(!TC)
            try{
                move.onRobotDeath(e);
            }
            catch(Exception ex){contain(ex);}
        try{
            radar.onRobotDeath(e);
        }
        catch(Exception ex){contain(ex);}
        try{
            gun.onRobotDeath(e);
        }
        catch(Exception ex){contain(ex);}

    }
    public void onHitByBullet(HitByBulletEvent e){
        if(!TC)
            try{
                move.onHitByBullet(e);
            }
            catch(Exception ex){contain(ex);}
    }
    public void onBulletHitBullet(BulletHitBulletEvent e){
        if(!TC)
            try{  move.onBulletHitBullet(e);
            }
            catch(Exception ex){contain(ex);}
    }
    public void onBulletHit(BulletHitEvent e){
        if(!TC)
            try{ move.onBulletHit(e);
            }
            catch(Exception ex){contain(ex);}
    }
    public void onPaint(java.awt.Graphics2D g){
        if(!TC)
            move.onPaint(g);
        gun.onPaint(g);
    }
    public void onDeath(DeathEvent e){
        try{ 
            gun.onDeath(e);
            finishes[getOthers()]++;
            System.out.println("Finishes: " + Arrays.toString(finishes));
            
            // Close logger
            if(dataLogger != null)
                dataLogger.close();
                
        }
        catch(Exception ex){contain(ex);}
    }
    public void onWin(WinEvent e){
        try{
            gun.onWin(e);
            finishes[0]++;
            System.out.println("Finishes: " + Arrays.toString(finishes));
            
            // Close logger
            if(dataLogger != null)
                dataLogger.close();
                
        }
        catch(Exception ex){contain(ex);}
    }

    public void contain(Exception e){

        e.printStackTrace();

        try{
            PrintStream out = new PrintStream(new RobocodeFileOutputStream(getDataFile((int)(Math.random()*100) + ".error")));
            e.printStackTrace(out);
            out.flush();
            out.close();
        }
        catch (IOException ioex){}
    }

    // Inter-gun-movement communication helpers:
    public Hashtable<String, Double> predictAllBulletPowers(){
        return move.predictAllBulletPowers();
    }

    public void bulletFired(Bullet b){
        if(!TC)
            try{
                move.bulletFired(b);
            }
            catch(Exception ex){contain(ex);}
    }

}
