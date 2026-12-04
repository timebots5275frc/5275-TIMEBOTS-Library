package frc.robot;

import edu.wpi.first.math.geometry.Translation3d;
import frc.robot.CustomTypes.MotorData;
import frc.robot.CustomTypes.PID;


public class Constants {


    //#region Button Constants
    /*
      * this is where button ID contstants should be defined
      */
    public static final class ButtonConstants{
        
    }

    public static final class PigeonConstants {
      public static final int PIGEON_CAN_ID = 9;
    }

    //#region Controller Constants
    public static final class ControllerConstants {
      public static final int XBOX_CONTROLLER_PORT = 0;
      public static final int JOYSTICK_PORT = 1;
      public static final double DEADZONE_DRIVE    = 0.1;
      public static final double DEADZONE_STEER    = 0.3;
    }

    //#region Input Constants
    public class InputConstants {

      public static final int JOYSTICK_PORT = 0;
      public static final int XBOX_CONTROLLER_PORT = 0;
      public static final int BUTTON_BOARD_PORT = 1;

    }

    //#region Tank Drive constants
    public static class TankDriveConstants {
        
      public static  PID DRIVE_PID = new PID(0.00015,0.0000005,0.00013,0); 
      public static final int FORWARD = 1; //flip sign to flip foward

      //current limits
      public static final int DRIVE_FREE_LIMIT = 45; 
      public static final int DRIVE_STALL_LIMIT = 60; 

      //define motor data
      public static final MotorData LEFT_LEADER_DATA = new MotorData(2, DRIVE_FREE_LIMIT, DRIVE_STALL_LIMIT, DRIVE_PID);
      public static final MotorData LEFT_FOLLOWER_DATA = new MotorData(3, DRIVE_FREE_LIMIT, DRIVE_STALL_LIMIT, DRIVE_PID);
      public static final MotorData RIGHT_LEADER_DATA = new MotorData(4, DRIVE_FREE_LIMIT, DRIVE_STALL_LIMIT, DRIVE_PID);
      public static final MotorData RIGHT_FOLLOWER_DATA = new MotorData(5, DRIVE_FREE_LIMIT, DRIVE_STALL_LIMIT, DRIVE_PID);


      //limits
      public static final double MAX_X_SPEED = 1.5; // meters per second
      public static final double MAX_Z_ROTATION = 180; // degrees per second

      //geomotry
      public static final double TRACK_WIDTH = 14.5 * MathConstants.INCH_TO_METER; 
      public static final double GEAR_RATIO = 10.71; 
      public static final double WHEEL_DIAMETER = 6 * MathConstants.INCH_TO_METER; 
      public static final double CONVERSION_FACTOR = (60 / (Math.PI * TankDriveConstants.WHEEL_DIAMETER)) * Constants.TankDriveConstants.GEAR_RATIO;// meters per second to rotations per minute
        
    }

    

    //#region Math Constants
    public static final class MathConstants
    {
      public static final double INCH_TO_METER = 0.0254;
      public static final double EPSILON = 1e-6;
    }

    //#region Vision Constants
    public class VisionConstants {

      public static final int VALUES_TO_AVERAGE = 5; // Number of values to average for smoothing the robot's position and rotation estimates
      
      public static final String LIMELIGHT_NAME = "limelight";

      public static final double HUB_FIELD_SPACE_Z_POSITION = 1.8288;
      public static final double RED_HUB_FIELD_SPACE_X_POSITION = 11.919;
      public static final double RED_HUB_FIELD_SPACE_Y_POSITION = 4.02844;
      public static final double BLUE_HUB_FIELD_SPACE_X_POSITION = 4.626; 
      public static final double BLUE_HUB_FIELD_SPACE_Y_POSITION = 4.02844; 
      public static final Translation3d RED_HUB_POSE = new Translation3d(RED_HUB_FIELD_SPACE_X_POSITION, RED_HUB_FIELD_SPACE_Y_POSITION,HUB_FIELD_SPACE_Z_POSITION);
      public static final Translation3d BLUE_HUB_POSE = new Translation3d(BLUE_HUB_FIELD_SPACE_X_POSITION, BLUE_HUB_FIELD_SPACE_Y_POSITION,HUB_FIELD_SPACE_Z_POSITION);


      /** Ignore MegaTag 2 estimates while the robot spins faster than this (deg/s), since gyro/camera latency makes them unreliable. */
      public static final double MAX_YAW_RATE_DEG_PER_SEC = 720.0;

      //PoseEstimator Queue
      /** Base XY standard deviation (meters) at 1 m with one tag. Raise if the pose jumps, lower if drift corrects too slowly. */
      public static final double BASE_XY_STD_DEV = 0.5;

      /** Huge theta std dev so the estimator ignores vision rotation and trusts the gyro. shouldn't need to be changed, change if gyro unreliable*/
      public static final double IGNORE_THETA_STD_DEV = 9999999;
    }
  }



      