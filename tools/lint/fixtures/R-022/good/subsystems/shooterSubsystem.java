public class shooterSubsystem { static final Column RPM = Column.num("shoot_rpm", "rpm", "x"); void logTo(FlightRecorder rec) { RPM.put(rec, rpm); } }
