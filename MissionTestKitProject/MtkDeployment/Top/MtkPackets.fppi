telemetry packets MtkPackets {

  packet CDH id 1 group 1 {
    CdhCore.cmdDisp.CommandsDispatched

    FileHandling.fileUplink.FilesReceived
    FileHandling.fileUplink.FilesReceivedFailed
    FileHandling.fileUplink.PacketsReceived
    FileHandling.fileDownlink.FilesSent
    FileHandling.fileDownlink.PacketsSent
    FileHandling.fileManager.CommandsExecuted

    cmdSeq.CS_LoadCommands
    cmdSeq.CS_CancelCommands
    cmdSeq.CS_CommandsExecuted
    cmdSeq.CS_SequencesCompleted
    ComCcsds.comQueue.comQueueDepth
    ComCcsds.comQueue.buffQueueDepth
    ComCcsds.commsBufferManager.TotalBuffs
    ComCcsds.commsBufferManager.CurrBuffs
    ComCcsds.commsBufferManager.HiBuffs
    #CdhCore.tlmSend.GroupConfigs
    #CdhCore.tlmSend.SectionEnabled

    rateGroup1Comp.RgMaxTime
    rateGroup2Comp.RgMaxTime
    rateGroup3Comp.RgMaxTime
  }

  packet CDHErrors id 2 group 1 {
    CdhCore.$health.PingLateWarnings
    CdhCore.cmdDisp.CommandsDropped
    CdhCore.events.EventsDropped

    FileHandling.fileUplink.Warnings
    FileHandling.fileDownlink.Warnings
    FileHandling.fileManager.Errors

    cmdSeq.CS_Errors
    ComCcsds.commsBufferManager.NoBuffs
    ComCcsds.commsBufferManager.EmptyBuffs

    rateGroup1Comp.RgCycleSlips
    rateGroup2Comp.RgCycleSlips
    rateGroup3Comp.RgCycleSlips
  }

  packet FlightTestKit id 50 group 1 {
    flightCtrl.Mode
    flightCtrl.TargetAltitude
    flightCtrl.MeasuredAgl
    flightCtrl.PositionX
    flightCtrl.PositionY
    flightCtrl.TargetX
    flightCtrl.TargetY
    flightCtrl.DistanceToTarget
    flightCtrl.ThrustCmd
    flightCtrl.FlightTime
    flightCtrl.FlightMaxAltitude
    flightCtrl.FlightDistance
    flightCtrl.FlightCount
  }

  packet FlightTestKitAttitude id 52 group 1 {
    flightCtrl.Roll
    flightCtrl.Pitch
    flightCtrl.Heading
    flightCtrl.RollCmd
    flightCtrl.PitchCmd
    flightCtrl.WindCompensation
    flightCtrl.MeasuredGravity
    flightCtrl.AirDensity
    flightCtrl.HoverRpm
    flightCtrl.ThrustMargin
    flightCtrl.MaxAirspeed
    flightCtrl.MaxTiltAccel
    flightCtrl.BlindThrustRatio
    flightCtrl.RangeValid
    flightCtrl.NavValid
    flightCtrl.NavSearching
    flightCtrl.NavReturning
    flightCtrl.RouteActionNow
    flightCtrl.PhotoCount
    flightCtrl.RouteLength
    flightCtrl.RouteIndex
  }

  packet FlightTestKitSim id 51 group 1 {
    heliSim.SimTime
    heliSim.Paused
    heliSim.PosX
    heliSim.PosY
    heliSim.Altitude
    heliSim.Agl
    heliSim.TerrainHeight
    heliSim.VerticalSpeed
    heliSim.GroundSpeed
    heliSim.Roll
    heliSim.Pitch
    heliSim.Yaw
    heliSim.Battery
    heliSim.SolarPower
    heliSim.HeaterPower
    heliSim.ElectronicsTemp
    heliSim.Power
    heliSim.RotorSpeed
    heliSim.Thrust
    heliSim.MaxThrust
    heliSim.LastTouchdownSpeed
    heliSim.TerrainSeed
    heliSim.TerrainSand
    heliSim.TerrainRocks
    heliSim.TerrainRockSize
    heliSim.PlacedRocks
  }

  packet FlightTestKitNavigation id 54 group 1 {
    heliSim.NavFeatures
    heliSim.GroundEffect
    heliSim.ImuTemperature
    heliSim.GyroBiasX
    heliSim.GyroBiasY
    heliSim.GyroBiasZ
    flightCtrl.NavFeatures
    flightCtrl.VerticalSpeed
    flightCtrl.GyroBiasX
    flightCtrl.GyroBiasY
    flightCtrl.GyroBiasZ
  }

  packet FlightTestKitEnvironment id 53 group 1 {
    heliSim.Gravity
    heliSim.SolarTime
    heliSim.AirTemperature
    heliSim.AirDensity
    heliSim.WindSpeed
    heliSim.WindDirection
    heliSim.Gust
    heliSim.DustOpacity
    heliSim.MeasuredRange
    heliSim.RangeValid
    heliSim.NavValid
    heliSim.RangefinderFault
    heliSim.NavcamFault
  }

  packet FlightTestKitRover id 55 group 1 {
    driveCtrl.Mode
    driveCtrl.EstX
    driveCtrl.EstY
    driveCtrl.EstYaw
    driveCtrl.EstRoll
    driveCtrl.EstPitch
    driveCtrl.EstSlip
    driveCtrl.GyroBias
    driveCtrl.VoValid
    driveCtrl.HazardRange
    driveCtrl.Battery
    driveCtrl.TargetX
    driveCtrl.TargetY
    driveCtrl.DistanceToGo
    driveCtrl.Odometer
    driveCtrl.DriveCount
    driveCtrl.RouteLength
    driveCtrl.RouteIndex
    driveCtrl.LastHazard
  }

  packet FlightTestKitRoverSim id 56 group 1 {
    roverSim.SimTime
    roverSim.PosX
    roverSim.PosY
    roverSim.Altitude
    roverSim.Yaw
    roverSim.Roll
    roverSim.Pitch
    roverSim.GroundSpeed
    roverSim.Slip
    roverSim.OnSand
    roverSim.Power
    roverSim.Battery
    roverSim.HazardRange
    roverSim.SolarTime
    roverSim.Paused
    roverSim.Crashed
    roverSim.TerrainSeed
    roverSim.TerrainSand
    roverSim.TerrainRocks
    roverSim.TerrainRockSize
    roverSim.PlacedRocks
  }

  packet FlightTestKitCubeSat id 57 group 1 {
    adcsCtrl.Mode
    adcsCtrl.PointingError
    adcsCtrl.EstRate
    adcsCtrl.GyroBias
    adcsCtrl.WheelMomentum
    adcsCtrl.Dumping
    adcsCtrl.StarValid
    adcsCtrl.SunValid
    adcsCtrl.TargetLatitude
    adcsCtrl.TargetLongitude
    adcsCtrl.TargetVisible
    adcsCtrl.ImageCount
    adcsCtrl.Battery
    adcsCtrl.Propellant
  }

  packet FlightTestKitOrbitSim id 58 group 1 {
    orbitSim.SimTime
    orbitSim.Altitude
    orbitSim.Latitude
    orbitSim.Longitude
    orbitSim.Speed
    orbitSim.PosX
    orbitSim.PosY
    orbitSim.PosZ
    orbitSim.QuatW
    orbitSim.QuatX
    orbitSim.QuatY
    orbitSim.QuatZ
    orbitSim.BodyRate
    orbitSim.OffNadir
    orbitSim.SunAngle
    orbitSim.InEclipse
    orbitSim.SolarPower
    orbitSim.Power
    orbitSim.Battery
    orbitSim.WheelMomentum
    orbitSim.Propellant
    orbitSim.ImageCount
    orbitSim.Paused
  }

  packet SystemRes1 id 5 group 2 {
    systemResources.MEMORY_TOTAL
    systemResources.MEMORY_USED
    systemResources.NON_VOLATILE_TOTAL
    systemResources.NON_VOLATILE_FREE
  }

  packet SystemRes3 id 6 group 2 {
    systemResources.CPU
    systemResources.CPU_00
    systemResources.CPU_01
    systemResources.CPU_02
    systemResources.CPU_03
    systemResources.CPU_04
    systemResources.CPU_05
    systemResources.CPU_06
    systemResources.CPU_07
    systemResources.CPU_08
    systemResources.CPU_09
    systemResources.CPU_10
    systemResources.CPU_11
    systemResources.CPU_12
    systemResources.CPU_13
    systemResources.CPU_14
    systemResources.CPU_15
  }

  packet DataProducts id 21 group 3 {
    DataProducts.dpCat.CatalogDps
    DataProducts.dpCat.DpsSent

    DataProducts.dpMgr.NumSuccessfulAllocations
    DataProducts.dpMgr.NumFailedAllocations
    DataProducts.dpMgr.NumDataProducts
    DataProducts.dpMgr.NumBytes

    DataProducts.dpWriter.NumBuffersReceived
    DataProducts.dpWriter.NumBytesWritten
    DataProducts.dpWriter.NumSuccessfulWrites
    DataProducts.dpWriter.NumFailedWrites
    DataProducts.dpWriter.NumErrors

    DataProducts.dpBufferAccumulator.BA_NumQueuedBuffers

    DataProducts.dpBufferManager.TotalBuffs
    DataProducts.dpBufferManager.CurrBuffs
    DataProducts.dpBufferManager.HiBuffs
    DataProducts.dpBufferManager.NoBuffs
    DataProducts.dpBufferManager.EmptyBuffs
  }

  packet Version1 id 22 group 2 {
    CdhCore.version.FrameworkVersion
    CdhCore.version.ProjectVersion
  }

  packet Version_Library1 id 23 group 2 {
    CdhCore.version.LibraryVersion01
    CdhCore.version.LibraryVersion02
  }

  packet Version_Library2 id 24 group 2 {
    CdhCore.version.LibraryVersion03
    CdhCore.version.LibraryVersion04
  }

  packet Version_Library3 id 25 group 2 {
    CdhCore.version.LibraryVersion05
    CdhCore.version.LibraryVersion06
  }

  packet Version_Library4 id 26 group 2 {
    CdhCore.version.LibraryVersion07
    CdhCore.version.LibraryVersion08
  }

  packet Version_Library5 id 27 group 2 {
    CdhCore.version.LibraryVersion09
    CdhCore.version.LibraryVersion10
  }

  packet Version_Custom1 id 28 group 2 {
    CdhCore.version.CustomVersion01
  }

  packet Version_Custom2 id 29 group 2 {
    CdhCore.version.CustomVersion02
  }

  packet Version_Custom3 id 30 group 2 {
    CdhCore.version.CustomVersion03
  }

  packet Version_Custom4 id 31 group 2 {
    CdhCore.version.CustomVersion04
  }

  packet Version_Custom5 id 32 group 2 {
    CdhCore.version.CustomVersion05
  }

  packet Version_Custom6 id 33 group 2 {
    CdhCore.version.CustomVersion06
  }

  packet Version_Custom7 id 34 group 2 {
    CdhCore.version.CustomVersion07
  }

  packet Version_Custom8 id 35 group 2 {
    CdhCore.version.CustomVersion08
  }

  packet Version_Custom9 id 36 group 2 {
    CdhCore.version.CustomVersion09
  }

  packet Version_Custom10 id 37 group 2 {
    CdhCore.version.CustomVersion10
  }

  # Uncomment to enable DpCompression subtopology
  #packet DpCompression id 38 group 3 {
    #DpCompression.dpZLibCompressorBufferManager.TotalBuffs
    #DpCompression.dpZLibCompressorBufferManager.CurrBuffs
    #DpCompression.dpZLibCompressorBufferManager.HiBuffs
    #DpCompression.dpZLibCompressorBufferManager.NoBuffs
    #DpCompression.dpZLibCompressorBufferManager.EmptyBuffs
  #}

} omit {
  CdhCore.cmdDisp.CommandErrors
  cmdSeq.CS_CurrentSequence
}
