//! ChBlender custom command hooks (ChBlender.h:91, :205-213) and the
//! background colour of ChBlender::SetBackground (ChBlender.h:141).
//! The texts are written verbatim: the importer executes them as Python.
use super::BlenderExport;
use crate::color::Color;
use std::fmt::Write;

/// Largest custom text of one hook, in bytes.
pub const MAX_COMMAND_BYTES: usize = 1024 * 1024;

/// The block that ChBlender::ExportScript and ExportData write around the
/// script of SetCustomBlenderCommandsScript and SetCustomBlenderCommandsData.
pub(super) fn custom_block(text: &mut String, custom: &str) {
    if !custom.is_empty() {
        text.push_str("# Custom user-added script:\n\n");
        text.push_str(custom);
        text.push_str("\n\n");
    }
}

/// The world colour of ChBlender::SetBackground, RGB in [0, 1]. Blender
/// renders the Background node of a node world and World.color otherwise.
pub(super) fn background(text: &mut String, color: Color) -> Option<()> {
    let Color { r, g, b } = color;
    if ![r, g, b].iter().all(|v| (0.0..=1.0).contains(v)) {
        return None;
    }
    writeln!(
        text,
        "chrono_background = ({r:?},{g:?},{b:?})\n\
         if bpy.context.scene.world:\n\
         \tbpy.context.scene.world.color = chrono_background\n\
         \tif bpy.context.scene.world.use_nodes and 'Background' in bpy.context.scene.world.node_tree.nodes:\n\
         \t\tbpy.context.scene.world.node_tree.nodes['Background'].inputs[0].default_value = (*chrono_background, 1)"
    )
    .ok()
}

impl BlenderExport {
    /// ChBlender::SetCustomCommands: Python lines written after the state of
    /// one owner on each later frame while the owner is selected. A call
    /// replaces the earlier text; an empty text writes an empty line, as the
    /// C++ does. An unknown owner or a text above MAX_COMMAND_BYTES is
    /// rejected with the state unchanged.
    pub fn set_custom_commands(&mut self, owner: usize, commands: &str) -> bool {
        if commands.len() > MAX_COMMAND_BYTES {
            return false;
        }
        let Some(slot) = self.commands.get_mut(owner) else {
            return false;
        };
        *slot = Some(commands.to_owned());
        true
    }

    /// Remove the text of one owner. ChBlender has no counterpart: its map
    /// keeps an entry for the lifetime of the exporter.
    pub fn clear_custom_commands(&mut self, owner: usize) -> bool {
        let Some(slot) = self.commands.get_mut(owner) else {
            return false;
        };
        *slot = None;
        true
    }

    /// The text of set_custom_commands, if an owner has one.
    pub fn custom_commands(&self, owner: usize) -> Option<&str> {
        self.commands.get(owner)?.as_deref()
    }

    /// ChBlender::SetCustomBlenderCommandsData: Python written in each later
    /// frame after its frame assets and before the first owner. Empty
    /// writes nothing. A text above MAX_COMMAND_BYTES is rejected with the
    /// state unchanged.
    pub fn set_custom_data(&mut self, text: &str) -> bool {
        if text.len() > MAX_COMMAND_BYTES {
            return false;
        }
        text.clone_into(&mut self.custom_data);
        true
    }

    /// ChBlender::GetCustomBlenderCommandsData.
    pub fn custom_data(&self) -> &str {
        &self.custom_data
    }
}
