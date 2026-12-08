// ======================================================================
// \title  DataProducer.hpp
// \brief  Records all INA780B power readings into data products at 5 Hz
// ======================================================================

#ifndef Billee_DataProducer_HPP
#define Billee_DataProducer_HPP

#include <atomic>

#include <Fw/Types/FileNameString.hpp>

#include "Components/DataProducer/DataProducerComponentAc.hpp"

namespace Billee {

class DataProducer final : public DataProducerComponentBase {
  public:
    //! InaManager polls at 10 Hz; keep every 2nd poll -> 5 Hz
    static constexpr U32 POLLS_PER_SAMPLE = 2;
    //! Sensors per poll (DRIVE1..6, ARM, SCIENCE, LOGIC)
    static constexpr U32 SENSORS_PER_POLL = 9;
    //! Polls per container: 16 x 234 B = 3744 B, so header + data fits one 4 KB buffer and one
    //! 4 KB LittleFS block. A full container is written about every 3.2 s.
    static constexpr U32 POLLS_PER_CONTAINER = 16;
    //! Container data size handed to dpGet. The topology static_asserts the resulting packet
    //! (header + hashes + this) fits DataProductsConfig::BuffMgr::dpBufferStoreSize.
    static constexpr FwSizeType CONTAINER_DATA_SIZE =
        POLLS_PER_CONTAINER * SENSORS_PER_POLL * (sizeof(FwDpIdType) + Billee::PowerSample::SERIALIZED_SIZE);

    explicit DataProducer(const char* const compName);
    ~DataProducer();

    //! \param catalogIdBase dpCat's base id, to build its command opcodes
    //! \param dpDir         directory dpWriter writes to; only files under it are ever deleted
    void configure(FwOpcodeType catalogIdBase, const char* dpDir);

  private:
    // Ports
    void powerReadingIn_handler(FwIndexType portNum,
                                const Billee::Subsystems& subsystem,
                                const Billee::PowerReading& reading) override;
    void powerReadingIn_overflowHook(FwIndexType portNum,
                                     const Billee::Subsystems& subsystem,
                                     const Billee::PowerReading& reading) override;
    Svc::SendFileResponse fileSendIn_handler(FwIndexType portNum,
                                             const Fw::StringBase& sourceFileName,
                                             const Fw::StringBase& destFileName,
                                             U32 offset,
                                             U32 length) override;
    void fileDoneIn_handler(FwIndexType portNum, const Svc::SendFileResponse& resp) override;

    // Commands
    void START_DATA_PRODUCTS_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) override;
    void STOP_DATA_PRODUCTS_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) override;

    // State machine
    bool Billee_DataProducerStateMachine_guard_isRecording(SmId smId,
                                                           Billee_DataProducerStateMachine::Signal signal) const override;
    void Billee_DataProducerStateMachine_action_stopRecording(SmId smId,
                                                              Billee_DataProducerStateMachine::Signal signal) override;
    void Billee_DataProducerStateMachine_action_clearContainers(SmId smId,
                                                                Billee_DataProducerStateMachine::Signal signal) override;
    void Billee_DataProducerStateMachine_action_beginRecording(SmId smId,
                                                               Billee_DataProducerStateMachine::Signal signal) override;

    // Helpers
    void writeSample(Billee::Subsystems subsystem, const Billee::PowerSample& sample);
    Fw::SerializeStatus serializeSample(Billee::Subsystems subsystem, const Billee::PowerSample& sample);
    void sendContainer();
    void sendCatalogCmd(FwOpcodeType localOpcode, Fw::CmdArgBuffer& args);
    void reportDropped();

    DpContainer m_container;
    bool m_haveContainer = false;  //!< m_container holds a buffer from dpMgr
    bool m_recording = false;
    bool m_catalogStreaming = false;  //!< BUILD_CATALOG + START_XMIT sent (once per boot)
    U32 m_pollCount = 0;
    bool m_keepPoll = false;  //!< the current poll is one of the 5 Hz ones
    Fw::Time m_pollTime;      //!< time stamped on every sensor of the current poll

    FwOpcodeType m_catalogIdBase = 0;
    Fw::FileNameString m_dpDir;
    Fw::FileNameString m_inFlightFile;  //!< file dpCat asked FileDownlink to send

    U32 m_samples = 0;
    U32 m_containersSent = 0;
    U32 m_filesDeleted = 0;
    U32 m_dropped = 0;
    std::atomic<U32> m_overflowDropped{0};  //!< incremented on InaManager's thread
};

}  // namespace Billee

#endif
