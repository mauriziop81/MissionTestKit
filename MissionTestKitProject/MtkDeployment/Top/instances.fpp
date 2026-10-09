module MtkDeployment {

  # ----------------------------------------------------------------------
  # Base ID Convention
  # ----------------------------------------------------------------------
  #
  # All Base IDs follow the 8-digit hex format: 0xDSSCCxxx
  #
  # Where:
  #   D   = Deployment digit (1-F)
  #   SS  = Subtopology digits (00 for main topology, 01-FF)
  #   CC  = Component digits (00-FF)
  #   xxx = Reserved for internal component items (events, commands, telemetry)
  #
  # The MissionTestKit components keep the base IDs they had in the Ref deployment.
  #

  # ----------------------------------------------------------------------
  # Defaults
  # ----------------------------------------------------------------------

  module Default {
    constant QUEUE_SIZE = 10
    constant STACK_SIZE = 64 * 1024
  }

  # ----------------------------------------------------------------------
  # Active component instances
  # ----------------------------------------------------------------------

  instance rateGroup1Comp: Svc.ActiveRateGroup base id 0x10001000 \
    queue size Default.QUEUE_SIZE \
    stack size Default.STACK_SIZE \
    priority 43

  instance rateGroup2Comp: Svc.ActiveRateGroup base id 0x10002000 \
    queue size Default.QUEUE_SIZE \
    stack size Default.STACK_SIZE \
    priority 42

  instance rateGroup3Comp: Svc.ActiveRateGroup base id 0x10003000 \
    queue size Default.QUEUE_SIZE \
    stack size Default.STACK_SIZE \
    priority 41

  instance cmdSeq: Svc.CmdSequencer base id 0x10006000 \
    queue size Default.QUEUE_SIZE \
    stack size Default.STACK_SIZE \
    priority 20

  # ----------------------------------------------------------------------
  # Queued component instances
  # ----------------------------------------------------------------------

  # The commands of a whole route (ROUTE_CLEAR, up to 16 ROUTE_ADD, ROUTE_START) arrive within a few
  # milliseconds and flightCtrl reads its queue once per tick (1 Hz): the queue must hold them all
  instance flightCtrl: MissionTestKit.FlightCtrl base id 0x10016000 \
    queue size 64

  # The drive software of the rover: the same for its routes (ROUTE_CLEAR, up to 32 ROUTE_ADD, ROUTE_START)
  instance driveCtrl: MissionTestKit.DriveCtrl base id 0x10028000 \
    queue size 64

  # The attitude software of the CubeSat: a few commands at a time
  instance adcsCtrl: MissionTestKit.AdcsCtrl base id 0x1002A000 \
    queue size 16

  # ----------------------------------------------------------------------
  # Passive component instances
  # ----------------------------------------------------------------------

  instance posixTime: Svc.PosixTime base id 0x10020000

  instance rateGroupDriverComp: Svc.RateGroupDriver base id 0x10021000

  instance systemResources: Svc.SystemResources base id 0x10023000

  instance linuxTimer: Svc.LinuxTimer base id 0x10024000

  instance comDriver: Drv.TcpClient base id 0x10025000

  instance heliSim: MissionTestKit.HeliSim base id 0x10026000

  instance roverSim: MissionTestKit.RoverSim base id 0x10027000

  instance orbitSim: MissionTestKit.OrbitSim base id 0x10029000

}