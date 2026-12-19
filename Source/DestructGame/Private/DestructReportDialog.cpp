// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "DestructReportDialog.h"

#include "DestructReports.h"

#include "Styling/CoreStyle.h"
#include "Widgets/Input/SButton.h"
#include "Widgets/Input/SMultiLineEditableTextBox.h"
#include "Widgets/Layout/SBorder.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/SBoxPanel.h"
#include "Widgets/Text/STextBlock.h"

#define LOCTEXT_NAMESPACE "DestructReportDialog"

void SDestructReportDialog::Construct(const FArguments& InArgs) {
    OnClose = InArgs._OnClose;
    GameState = InArgs._GameState;
    const FSlateFontInfo Title = FCoreStyle::GetDefaultFontStyle("Bold", 16);
    const FSlateFontInfo Body = FCoreStyle::GetDefaultFontStyle("Regular", 11);
    const FText Explain = DestructReports::IsEnabled()
        ? LOCTEXT("Explain",
                  "Describe what went wrong. The report holds your note, the game's version and state, this PC's operating "
                  "system, processor, graphics card and memory, and the game's recent log. Nothing else is sent.")
        : LOCTEXT("Off", "Reports are off in this build (a local build, or started with -NoAppReports), so this can't be "
                         "sent. Please open an issue on github.com/ssjrocks/destructinator instead.");
    ChildSlot.HAlign(HAlign_Center).VAlign(VAlign_Center)[
        SNew(SBox).WidthOverride(640.f)[
            SNew(SBorder)
                .BorderImage(FCoreStyle::Get().GetBrush("WhiteBrush"))
                .BorderBackgroundColor(FLinearColor(0.015f, 0.015f, 0.018f, 0.94f))
                .Padding(20.f)[
                    SNew(SVerticalBox)
                    + SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 8)[
                        SNew(STextBlock).Font(Title).Text(LOCTEXT("Title", "Report a problem"))]
                    + SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 12)[
                        SNew(STextBlock).Font(Body).AutoWrapText(true).Text(Explain)]
                    + SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 12)[
                        SNew(SBox).HeightOverride(160.f)[
                            SAssignNew(Note, SMultiLineEditableTextBox).Font(Body).AutoWrapText(true)
                                .HintText(LOCTEXT("Hint", "What happened, and what were you doing?"))]]
                    + SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 12)[
                        SAssignNew(Status, STextBlock).Font(Body).AutoWrapText(true)]
                    + SVerticalBox::Slot().AutoHeight().HAlign(HAlign_Right)[
                        SNew(SHorizontalBox)
                        + SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 8, 0)[
                            SAssignNew(SendButton, SButton)
                                .IsEnabled(DestructReports::IsEnabled())
                                .Text(LOCTEXT("Send", "Send"))
                                .OnClicked(this, &SDestructReportDialog::Send)]
                        + SHorizontalBox::Slot().AutoWidth()[
                            SNew(SButton).Text(LOCTEXT("Close", "Close")).OnClicked(this, &SDestructReportDialog::Close)]]]]];
}

TSharedPtr<SWidget> SDestructReportDialog::FocusTarget() const { return Note; }

FReply SDestructReportDialog::Send() {
    if (bSending) return FReply::Handled();
    const FString Text = Note->GetText().ToString().TrimStartAndEnd();
    if (Text.IsEmpty()) {
        Status->SetText(LOCTEXT("Empty", "Please write a few words about what happened first."));
        return FReply::Handled();
    }
    bSending = true;
    SendButton->SetEnabled(false);
    Status->SetText(LOCTEXT("Sending", "Sending..."));
    TWeakPtr<SDestructReportDialog> Weak = StaticCastSharedRef<SDestructReportDialog>(AsShared());
    DestructReports::SendProblemReport(Text, GameState, [Weak](bool bSent) {
        if (TSharedPtr<SDestructReportDialog> Self = Weak.Pin()) {
            Self->Status->SetText(bSent ? LOCTEXT("Sent", "Sent. Thank you!")
                                        : LOCTEXT("Queued", "The report server couldn't be reached; the report will be sent "
                                                            "the next time the game starts."));
            Self->bSending = false;
        }
    });
    return FReply::Handled();
}

FReply SDestructReportDialog::Close() {
    OnClose.ExecuteIfBound();
    return FReply::Handled();
}

#undef LOCTEXT_NAMESPACE
