use std::{error::Error, sync::mpsc::Sender};

use tokio::sync::mpsc;

use evdev::FFEffectData;

use crate::input::{capability::Capability, output_event::OutputEvent};

/// A [SourceCommand] is a message that can be sent to a [SourceDevice] over
/// a channel.
#[derive(Debug, Clone)]
pub enum SourceCommand {
    WriteEvent(OutputEvent),
    UploadEffect(
        FFEffectData,
        Sender<Result<i16, Box<dyn Error + Send + Sync>>>,
    ),
    UpdateEffect(i16, FFEffectData),
    EraseEffect(i16, Sender<Result<(), Box<dyn Error + Send + Sync>>>),
    ResetEffects,
    GetEventFilter(Sender<Vec<Capability>>),
    SetEventFilter(Vec<Capability>),
    /// Prepare for system sleep; replies once done.
    Suspend(mpsc::Sender<()>),
    /// Undo [SourceCommand::Suspend] after wake; replies once done.
    Resume(mpsc::Sender<()>),
    Stop,
}
