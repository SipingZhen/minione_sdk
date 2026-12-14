import QtQuick 2.12
import QtQuick.Controls 2.12

Button {
    text: "Hold to lift"
    onPressedChanged: MinioneShortcuts.setButtonHeld(pressed)
    ToolTip.visible: hovered
    ToolTip.text: "Hold Ctrl+Shift+R, release to drop"
}
