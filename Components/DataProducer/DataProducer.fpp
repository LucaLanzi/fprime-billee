module Billee {

    @ Records the voltage/current/power of all 9 INA780B sensors (Logic, Drive 1-6, Science,
    @ Arm) into data products at 5 Hz.
    @
    @ Full containers go dpMgr -> dpWriter -> /lfs/dp/*.fdp, and dpCat streams each new file to
    @ the GDS as soon as it is written (START_XMIT_CATALOG with remainActive). The flash is only
    @ a buffer: dpCat's file downlinks pass through this component, which deletes each file
    @ once FileDownlink reports it sent (param DELETE_AFTER_DOWNLINK). A power loss costs only
    @ the files not yet downlinked; those stay on flash for the next catalog build.
    active component DataProducer {

        @ Start/stop/restart logic (see DataProducerStateMachine.fpp)
        state machine instance recorder: DataProducerStateMachine

        # ----------------------------------------------------------------------
        # Ports
        # ----------------------------------------------------------------------

        @ Every reading from InaManager (9 per poll, 10 Hz). `hook` on overflow so a dropped
        @ reading is counted instead of asserting in InaManager's thread.
        async input port powerReadingIn: Billee.PowerReadingPort hook

        @ Sends commands straight to dpCat (BUILD_CATALOG, START_XMIT_CATALOG) so one ground
        @ command starts the whole pipeline
        output port catalogCmdOut: Fw.Cmd

        @ dpCat's file downlink requests, passed through to FileDownlink.SendFile
        sync input port fileSendIn: Svc.SendFileRequest

        @ To FileDownlink.SendFile
        output port fileSendOut: Svc.SendFileRequest

        @ FileDownlink's completion for the file in flight. Sync: the delete runs on FileDownlink's
        @ thread, never on a rate group.
        sync input port fileDoneIn: Svc.SendFileComplete

        @ Completion passed on to dpCat.fileDone
        output port fileDoneOut: Svc.SendFileComplete

        # ----------------------------------------------------------------------
        # Data products
        # ----------------------------------------------------------------------

        product get port productGetOut

        product send port productSendOut

        @ Logic board INA780B sample
        product record LogicPower: Billee.PowerSample id 0

        @ Drivetrain sample, one per wheel (sensor = DRIVE1..DRIVE6)
        product record DrivePower: Billee.PowerSample id 1

        @ Science subsystem INA780B sample
        product record SciencePower: Billee.PowerSample id 2

        @ Arm subsystem INA780B sample
        product record ArmPower: Billee.PowerSample id 3

        @ All four subsystems' samples, in poll order. One container (not four) keeps the
        @ number of dpBufferManager buffers in use to two.
        product container PowerContainer id 0 default priority 10

        # ----------------------------------------------------------------------
        # Commands, parameters
        # ----------------------------------------------------------------------

        @ Start recording. If already recording, the current recording is stopped (partial
        @ container sent), the containers cleared, and a new recording started.
        async command START_DATA_PRODUCTS opcode 0x00

        @ Stop recording. The partly filled container is sent so nothing recorded is lost.
        @ Files already written keep downlinking.
        async command STOP_DATA_PRODUCTS opcode 0x01

        @ true = delete each .fdp from /lfs once FileDownlink reports it sent. FileDownlink's
        @ "sent" means handed to the radio/UART link, NOT acknowledged by the GDS: set false
        @ for runs where the GDS may be disconnected, then downlink the leftovers later.
        param DELETE_AFTER_DOWNLINK: bool default true id 0 set opcode 0x10 save opcode 0x11

        # ----------------------------------------------------------------------
        # Telemetry, events
        # ----------------------------------------------------------------------

        @ Sensor samples written into containers since boot
        telemetry SamplesRecorded: U32 id 0

        @ Containers sent to dpWriter since boot
        telemetry ContainersSent: U32 id 1

        @ .fdp files deleted after downlink since boot
        telemetry FilesDeleted: U32 id 2

        @ Readings lost: queue overflow or no free container buffer
        telemetry ReadingsDropped: U32 id 3

        event RecordingStarted \
            severity activity high id 0 format "Power data products: recording at 5 Hz"

        event RecordingStopped(samples: U32 @< samples recorded since boot
        ) \
            severity activity high id 1 format "Power data products: stopped ({} samples since boot)"

        event ContainerGetFailed \
            severity warning high id 2 \
            format "Power data products: no free container buffer, samples dropped" throttle 5

        event FileDeleteFailed(file: string size 100, stat: I32) \
            severity warning low id 3 format "Could not delete downlinked {} (status {})" throttle 5

        ###############################################################################
        # Standard AC Ports: Required for Channels, Events, Commands, and Parameters  #
        ###############################################################################
        time get port timeCaller
        command reg port cmdRegOut
        command recv port cmdIn
        command resp port cmdResponseOut
        text event port logTextOut
        event port logOut
        telemetry port tlmOut
        param get port prmGetOut
        param set port prmSetOut
    }
}
