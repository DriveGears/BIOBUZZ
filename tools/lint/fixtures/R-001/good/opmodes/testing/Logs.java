@TeleOp(name = "Logs (x)", group = "Testing")
public class Logs extends LinearOpMode {
    public void runOpMode() { FlightRecorder rec = FlightRecorder.start("x"); rec.close(); }
}
