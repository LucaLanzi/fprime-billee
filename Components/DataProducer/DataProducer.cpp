// ======================================================================
// \title  DataProducer.cpp
// \brief  Records all INA780B power readings into data products at 5 Hz
// ======================================================================

#include "Components/DataProducer/DataProducer.hpp"

#include <cstring>

#include <Fw/Types/WaitEnumAc.hpp>
#include <Os/FileSystem.hpp>

namespace Billee {

namespace {
// Svc::DpCatalog command opcodes (lib/fprime/Svc/DpCatalog/DpCatalog.fpp). Its generated
// OPCODE_* constants are protected, so they are mirrored here.
constexpr FwOpcodeType DPCAT_BUILD_CATALOG = 0x0;
constexpr FwOpcodeType DPCAT_START_XMIT_CATALOG = 0x1;
}  // namespace

DataProducer ::DataProducer(const char* const compName) : DataProducerComponentBase(compName) {}

DataProducer ::~DataProducer() {}

void DataProducer ::configure(FwOpcodeType catalogIdBase, const char* dpDir) {
    this->m_catalogIdBase = catalogIdBase;
    this->m_dpDir = dpDir;
}

// ----------------------------------------------------------------------
// Readings
// ----------------------------------------------------------------------

void DataProducer ::powerReadingIn_handler(FwIndexType portNum,
                                           const Billee::Subsystems& subsystem,
                                           const Billee::PowerReading& reading) {
    if (!this->m_recording) {
        return;
    }
    // InaManager sends DRIVE1 first in every poll: that marks a new poll
    if (reading.get_sourceId() == Billee::InaSensorId::DRIVE1) {
        this->m_keepPoll = (this->m_pollCount++ % POLLS_PER_SAMPLE) == 0;
        if (this->m_keepPoll) {
            this->m_pollTime = this->getTime();
        }
    }
    if (!this->m_keepPoll) {
        return;
    }
    const Billee::PowerSample sample(this->m_pollTime.getSeconds(), this->m_pollTime.getUSeconds(),
                                     reading.get_sourceId(), reading.get_voltage(), reading.get_current(),
                                     reading.get_power(), reading.get_valid());
    this->writeSample(subsystem, sample);
}

void DataProducer ::powerReadingIn_overflowHook(FwIndexType portNum,
                                                const Billee::Subsystems& subsystem,
                                                const Billee::PowerReading& reading) {
    this->m_overflowDropped++;
}

void DataProducer ::writeSample(Billee::Subsystems subsystem, const Billee::PowerSample& sample) {
    // Two attempts: if the container is full, send it and retry in a fresh one
    for (U32 attempt = 0; attempt < 2; attempt++) {
        if (!this->m_haveContainer) {
            if (this->dpGet_PowerContainer(CONTAINER_DATA_SIZE, this->m_container) != Fw::Success::SUCCESS) {
                this->log_WARNING_HI_ContainerGetFailed();
                break;
            }
            this->m_haveContainer = true;
        }
        const Fw::SerializeStatus status = this->serializeSample(subsystem, sample);
        if (status == Fw::FW_SERIALIZE_OK) {
            this->m_samples++;
            this->tlmWrite_SamplesRecorded(this->m_samples);
            return;
        }
        if (status != Fw::FW_SERIALIZE_NO_ROOM_LEFT) {
            break;
        }
        this->sendContainer();
    }
    this->m_dropped++;
    this->reportDropped();
}

Fw::SerializeStatus DataProducer ::serializeSample(Billee::Subsystems subsystem, const Billee::PowerSample& sample) {
    switch (subsystem.e) {
        case Billee::Subsystems::DRIVETRAIN:
            return this->m_container.serializeRecord_DrivePower(sample);
        case Billee::Subsystems::ARM:
            return this->m_container.serializeRecord_ArmPower(sample);
        case Billee::Subsystems::SCIENCE:
            return this->m_container.serializeRecord_SciencePower(sample);
        default:
            return this->m_container.serializeRecord_LogicPower(sample);
    }
}

void DataProducer ::sendContainer() {
    if (!this->m_haveContainer) {
        return;
    }
    // Containers are only taken when a sample is about to be written, so a held container is
    // never empty: no empty .fdp files.
    this->dpSend(this->m_container);
    this->m_haveContainer = false;
    this->m_containersSent++;
    this->tlmWrite_ContainersSent(this->m_containersSent);
}

void DataProducer ::reportDropped() {
    this->tlmWrite_ReadingsDropped(this->m_dropped + this->m_overflowDropped.load());
}

// ----------------------------------------------------------------------
// Downlink pass-through: dpCat -> here -> FileDownlink, and back
// ----------------------------------------------------------------------

Svc::SendFileResponse DataProducer ::fileSendIn_handler(FwIndexType portNum,
                                                        const Fw::StringBase& sourceFileName,
                                                        const Fw::StringBase& destFileName,
                                                        U32 offset,
                                                        U32 length) {
    // dpCat sends one file at a time and only asks for the next after fileDone, so this is
    // never overwritten while a file is in flight.
    this->m_inFlightFile = sourceFileName;
    return this->fileSendOut_out(0, sourceFileName, destFileName, offset, length);
}

void DataProducer ::fileDoneIn_handler(FwIndexType portNum, const Svc::SendFileResponse& resp) {
    Fw::ParamValid valid = Fw::ParamValid::INVALID;
    const bool deleteAfter = this->paramGet_DELETE_AFTER_DOWNLINK(valid);
    // Only ever delete dpWriter's own files: "<dpDir>/..."
    const FwSizeType dirLen = this->m_dpDir.length();
    const bool inDpDir = dirLen > 0 && this->m_inFlightFile.length() > dirLen &&
                         this->m_inFlightFile.toChar()[dirLen] == '/' &&
                         ::strncmp(this->m_inFlightFile.toChar(), this->m_dpDir.toChar(), dirLen) == 0;
    if (deleteAfter && inDpDir && resp.get_status() == Svc::SendFileStatus::STATUS_OK) {
        const Os::FileSystem::Status stat = Os::FileSystem::removeFile(this->m_inFlightFile.toChar());
        if (stat == Os::FileSystem::OP_OK) {
            this->m_filesDeleted++;
            this->tlmWrite_FilesDeleted(this->m_filesDeleted);
        } else {
            this->log_WARNING_LO_FileDeleteFailed(this->m_inFlightFile, static_cast<I32>(stat));
        }
    }
    this->fileDoneOut_out(0, resp);
}

// ----------------------------------------------------------------------
// Commands
// ----------------------------------------------------------------------

void DataProducer ::START_DATA_PRODUCTS_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
    this->recorder_sendSignal_start();
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void DataProducer ::STOP_DATA_PRODUCTS_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
    this->recorder_sendSignal_stop();
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

// ----------------------------------------------------------------------
// State machine
// ----------------------------------------------------------------------

bool DataProducer ::Billee_DataProducerStateMachine_guard_isRecording(
    SmId smId,
    Billee_DataProducerStateMachine::Signal signal) const {
    return this->m_recording;
}

void DataProducer ::Billee_DataProducerStateMachine_action_stopRecording(
    SmId smId,
    Billee_DataProducerStateMachine::Signal signal) {
    this->sendContainer();
    this->m_recording = false;
    this->reportDropped();
    this->log_ACTIVITY_HI_RecordingStopped(this->m_samples);
}

void DataProducer ::Billee_DataProducerStateMachine_action_clearContainers(
    SmId smId,
    Billee_DataProducerStateMachine::Signal signal) {
    // stopRecording already sent any held container; this only resets the sampling phase
    FW_ASSERT(!this->m_haveContainer);
    this->m_pollCount = 0;
    this->m_keepPoll = false;
}

void DataProducer ::Billee_DataProducerStateMachine_action_beginRecording(
    SmId smId,
    Billee_DataProducerStateMachine::Signal signal) {
    // Once per boot: build the catalog (picks up any files a power loss left on flash) and
    // start streaming with remainActive, so every file dpWriter writes from now on is
    // downlinked as soon as it lands. Never rebuilt while streaming: a rebuild while a file
    // is in flight would leave dpCat's in-flight node dangling.
    if (!this->m_catalogStreaming && this->isConnected_catalogCmdOut_OutputPort(0)) {
        Fw::CmdArgBuffer noArgs;
        this->sendCatalogCmd(DPCAT_BUILD_CATALOG, noArgs);

        Fw::CmdArgBuffer xmitArgs;
        Fw::SerializeStatus stat = xmitArgs.serializeFrom(Fw::Wait(Fw::Wait::NO_WAIT));
        FW_ASSERT(stat == Fw::FW_SERIALIZE_OK, stat);
        stat = xmitArgs.serializeFrom(true);  // remainActive
        FW_ASSERT(stat == Fw::FW_SERIALIZE_OK, stat);
        this->sendCatalogCmd(DPCAT_START_XMIT_CATALOG, xmitArgs);
        this->m_catalogStreaming = true;
    }
    this->m_recording = true;
    this->log_ACTIVITY_HI_RecordingStarted();
}

void DataProducer ::sendCatalogCmd(FwOpcodeType localOpcode, Fw::CmdArgBuffer& args) {
    // dpCat answers on its CmdStatus port -> cmdDisp, which logs OpCodeCompleted/OpCodeError
    // for it like any ground command.
    this->catalogCmdOut_out(0, this->m_catalogIdBase + localOpcode, 0, args);
}

}  // namespace Billee
