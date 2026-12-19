// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "DestructUpdateCheck.h"

#include "Dom/JsonObject.h"
#include "HttpModule.h"
#include "Interfaces/IHttpRequest.h"
#include "Interfaces/IHttpResponse.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"

DEFINE_LOG_CATEGORY_STATIC(LogDestructUpdate, Log, All);

namespace {
const TCHAR* kReleasesApi = TEXT("https://api.github.com/repos/ssjrocks/destructinator/releases?per_page=20");

TArray<int32> Parse(FString V) {
    V.RemoveFromStart(TEXT("v"));
    int32 Cut;
    if (V.FindChar(TEXT('-'), Cut)) V.LeftInline(Cut);
    TArray<FString> Parts;
    V.ParseIntoArray(Parts, TEXT("."));
    TArray<int32> Out;
    for (const FString& P : Parts) Out.Add(FCString::Atoi(*P));
    while (Out.Num() < 3) Out.Add(0);
    return Out;
}
}  // namespace

int32 FDestructUpdateCheck::Compare(const FString& A, const FString& B) {
    const TArray<int32> X = Parse(A), Y = Parse(B);
    for (int32 I = 0; I < FMath::Max(X.Num(), Y.Num()); ++I) {
        const int32 L = X.IsValidIndex(I) ? X[I] : 0, R = Y.IsValidIndex(I) ? Y[I] : 0;
        if (L != R) return L < R ? -1 : 1;
    }
    return 0;
}

void FDestructUpdateCheck::Start(const FString& CurrentVersion) {
    TSharedRef<IHttpRequest, ESPMode::ThreadSafe> Req = FHttpModule::Get().CreateRequest();
    Req->SetURL(kReleasesApi);
    Req->SetVerb(TEXT("GET"));
    Req->SetHeader(TEXT("Accept"), TEXT("application/vnd.github+json"));
    Req->SetHeader(TEXT("User-Agent"), TEXT("Destructinator-update-check"));
    Req->SetTimeout(20.f);
    TWeakPtr<FDestructUpdateCheck> Weak = AsShared();
    Req->OnProcessRequestComplete().BindLambda([Weak, CurrentVersion](FHttpRequestPtr, FHttpResponsePtr Resp, bool bOk) {
        TSharedPtr<FDestructUpdateCheck> Self = Weak.Pin();
        if (!Self) return;
        if (!bOk || !Resp.IsValid() || Resp->GetResponseCode() != 200) {
            UE_LOG(LogDestructUpdate, Log, TEXT("Update check: no answer from GitHub (%d)"), Resp ? Resp->GetResponseCode() : 0);
            return;
        }
        TArray<TSharedPtr<FJsonValue>> Releases;
        if (!FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Resp->GetContentAsString()), Releases)) return;
        FString Best = CurrentVersion, Url;
        for (const TSharedPtr<FJsonValue>& V : Releases) {
            const TSharedPtr<FJsonObject>* O;
            if (!V->TryGetObject(O) || (*O)->GetBoolField(TEXT("draft"))) continue;
            const FString Tag = (*O)->GetStringField(TEXT("tag_name"));
            if (Compare(Tag, Best) > 0) {
                Best = Tag;
                Url = (*O)->GetStringField(TEXT("html_url"));
            }
        }
        if (!Url.IsEmpty() && Url.StartsWith(TEXT("https://github.com/ssjrocks/destructinator/"))) {
            Self->NewVersion = Best.StartsWith(TEXT("v")) ? Best.RightChop(1) : Best;
            Self->PageUrl = Url;
            UE_LOG(LogDestructUpdate, Log, TEXT("Update check: %s is out (this is %s)"), *Best, *CurrentVersion);
        } else {
            UE_LOG(LogDestructUpdate, Log, TEXT("Update check: %s is the newest"), *CurrentVersion);
        }
    });
    Req->ProcessRequest();
}
