package jk.melee.surf;

import java.awt.geom.*;
import java.util.*;
import jk.tree.KDTree;
import jk.mega.BulletPowerPredictor;

public class EnemyInfo{
    public String name;
    public double heading, velocity;
    public int lastScanTime;
    public int lastHitByTime;
    public double energy, lastEnergy, gunHeat, virtualGunHeat;
    public Point2D.Double location;

    public Hashtable<String,KDTree.WeightedManhattan<MeleeScan>> targets;
    public KDTree.WeightedManhattan<MeleeScan> defaultAim;

    public BulletPowerPredictor bulletPowerPredictor;

    public double latVel, advVel, accel, distLast10, distToE, distToNearest, distToWall, distToCorner;
    public int enemiesAlive, timeSinceReverse;

    public double[] targetDescriptor(){
        double BFT = distToNearest/14;
        return new double[]{// value                       normalize    weighting
                        Math.abs(latVel)                     *(1/8.0)        *10,
                        (accel+2)                            *(1/3.)         *3,
                        (advVel + 8)                         *(1/16.0)       *2,
                        distLast10                           *(1/80.)        *2,
                        1./(1+2*timeSinceReverse/BFT)        *(1)            *2,
                        distToE                              *(1/1200.0)     *1,
                        distToNearest                        *(1/1200.0)     *2,
                        distToWall                           *(1/500.0)      *2,
                        1./(1.+enemiesAlive)                 *(1.)           *4,
                        distToCorner                         *(1/700.0)      *2
                        };
    }
}
