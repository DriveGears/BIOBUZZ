public class turretSubsystem { Servo led; turretSubsystem(Hardware robot) { led = robot.shooterLED; } void c() { led.setPosition(0.7); } }
