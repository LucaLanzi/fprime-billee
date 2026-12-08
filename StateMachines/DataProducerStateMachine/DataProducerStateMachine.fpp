module Billee {
    @ Power data-product recorder (DataProducer).
    @
    @ Every start goes through CHECK: if a recording is already running it is stopped (its
    @ partly filled container is sent, so nothing recorded is lost), the containers are cleared,
    @ and a fresh recording begins. Filling and sending full containers happens in DataProducer's
    @ C++ while RECORDING.
    state machine DataProducerStateMachine {

        @ Nothing recorded at boot
        initial enter IDLE

        @ Ground START_DATA_PRODUCTS
        signal start

        @ Ground STOP_DATA_PRODUCTS
        signal stop

        @ Is a recording currently running?
        guard isRecording

        @ Send the partly filled container (if any) and stop recording
        action stopRecording

        @ Forget any container/sample state so the next recording starts from empty
        action clearContainers

        @ Start the catalog stream (first time after boot) and start recording
        action beginRecording

        choice CHECK {
            if isRecording do {stopRecording, clearContainers, beginRecording} enter RECORDING \
                else do {clearContainers, beginRecording} enter RECORDING
        }

        state IDLE {
            on start enter CHECK
        }

        state RECORDING {
            on start enter CHECK
            on stop do {stopRecording} enter IDLE
        }
    }
}
