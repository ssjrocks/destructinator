// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "DestructReports.h"

#include "appreports.h"

#include "Async/Async.h"
#include "Misc/CommandLine.h"
#include "Misc/ConfigCacheIni.h"
#include "Misc/CoreDelegates.h"
#include "Misc/OutputDeviceRedirector.h"
#include "Misc/Paths.h"
#include "Modules/ModuleManager.h"

namespace {

std::string Utf8(const FString& S) { return std::string(TCHAR_TO_UTF8(*S)); }

// Unreal's log lines (Log and more important) go into the reporter's in-memory ring, sent with each report.
// Except the CSV profiler's "loginid" line: a per-machine id that the report needs no more than its install id.
class FLogForwarder : public FOutputDevice {
public:
    virtual void Serialize(const TCHAR* V, ELogVerbosity::Type Verbosity, const FName& Category) override {
        if ((Verbosity & ELogVerbosity::VerbosityMask) > ELogVerbosity::Log) return;
        if (FCString::Strstr(V, TEXT("loginid=")) != nullptr) return;
        appreports::log(Utf8(FString::Printf(TEXT("%s: %s"), *Category.ToString(), V)));
    }
    virtual bool CanBeUsedOnAnyThread() const override { return true; }
    virtual bool CanBeUsedOnMultipleThreads() const override { return true; }
};

class FDestructReportsModule : public IModuleInterface {
public:
    virtual void StartupModule() override {
        if (GIsEditor || IsRunningCommandlet() || FParse::Param(FCommandLine::Get(), TEXT("NoAppReports"))) return;
        FString Version = TEXT("0.0.0");
        GConfig->GetString(TEXT("/Script/EngineSettings.GeneralProjectSettings"), TEXT("ProjectVersion"), Version, GGameIni);
        const FString StateDir = FPaths::ConvertRelativePathToFull(FPaths::ProjectSavedDir());
        appreports::init("io.github.ssjrocks.Destructinator", "Destructinator", Utf8(Version), Utf8(StateDir));
        if (!appreports::enabled()) return;
        Forwarder = MakeUnique<FLogForwarder>();
        GLog->AddOutputDevice(Forwarder.Get());
        // Checks and fatal errors end the process through Unreal's own error path, not a signal: record them
        // here (the report is saved to disk first and sent now or at the next start).
        SystemError = FCoreDelegates::OnHandleSystemError.AddLambda(
            [] { appreports::reportError("fatal", Utf8(FString(GErrorHist))); });
        UE_LOG(LogInit, Log, TEXT("DestructReports: crash and problem reports on (version %s)"), *Version);
    }

    virtual void ShutdownModule() override {
        if (Forwarder) GLog->RemoveOutputDevice(Forwarder.Get());
        Forwarder.Reset();
        FCoreDelegates::OnHandleSystemError.Remove(SystemError);
    }

private:
    TUniquePtr<FLogForwarder> Forwarder;
    FDelegateHandle SystemError;
};

}  // namespace

IMPLEMENT_MODULE(FDestructReportsModule, DestructReports)

namespace DestructReports {

bool IsEnabled() { return appreports::enabled(); }

void SendProblemReport(const FString& Note, const TMap<FString, FString>& Extra, TFunction<void(bool)> OnDone) {
    std::map<std::string, std::string> E;
    for (const auto& [K, V] : Extra) E[Utf8(K)] = Utf8(V);
    appreports::sendReport(Utf8(Note), E, [OnDone = MoveTemp(OnDone)](bool bSent) {
        if (OnDone) AsyncTask(ENamedThreads::GameThread, [OnDone, bSent] { OnDone(bSent); });
    });
}

void Attach(const FString& Name, TFunction<FString()> Provider) {
    appreports::attach(Utf8(Name), [Provider = MoveTemp(Provider)] { return Utf8(Provider()); });
}

}  // namespace DestructReports
