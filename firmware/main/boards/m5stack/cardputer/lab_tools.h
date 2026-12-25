#ifndef CARDPUTER_LAB_TOOLS_H
#define CARDPUTER_LAB_TOOLS_H

// Workbench MCP tools for the Cardputer: device diagnostics, the Grove I2C port,
// the apps installed by Launcher and small step scripts stored on the SD card.
namespace lab_tools {

void Register();

// Physical confirmation of a pending lab action. Enter accepts, Esc cancels.
// Returns true when the key was consumed by a pending, unexpired action.
bool ResolveConfirmation(bool accept);

// Esc with nothing to cancel: stops the background script, else the UART reader. False if nothing ran.
bool StopFromKey();

// Alt+1..9: runs the SD script named alt1..alt9.
void RunShortcut(int number);

// Tab: shows or hides the idle dashboard (clock, battery, RAM, running script values).
void ToggleDashboard();

}  // namespace lab_tools

#endif  // CARDPUTER_LAB_TOOLS_H
