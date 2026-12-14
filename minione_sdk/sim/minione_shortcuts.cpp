#include <QCoreApplication>
#include <QKeyEvent>

#include <gz/gui/Plugin.hh>
#include <gz/msgs/boolean.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/transport/Node.hh>

namespace minione
{
class MinioneShortcuts : public gz::gui::Plugin
{
    Q_OBJECT

public:
    Q_INVOKABLE void setButtonHeld(bool held)
    {
        update(keyHeld_, held);
    }

    bool eventFilter(QObject* object, QEvent* event) override
    {
        if (event->type() == QEvent::ApplicationDeactivate || event->type() == QEvent::WindowDeactivate)
            update(false, false);

        if (event->type() == QEvent::KeyPress || event->type() == QEvent::KeyRelease ||
            event->type() == QEvent::ShortcutOverride)
        {
            auto* key = static_cast<QKeyEvent*>(event);
            const auto code = key->key();
            if (event->type() == QEvent::KeyRelease)
            {
                if (!key->isAutoRepeat() && (code == Qt::Key_R || code == Qt::Key_Control || code == Qt::Key_Shift))
                    update(false, buttonHeld_);
            }
            else if (code == Qt::Key_R && key->modifiers() == (Qt::ControlModifier | Qt::ShiftModifier))
            {
                if (event->type() == QEvent::ShortcutOverride)
                    event->accept();
                else if (!key->isAutoRepeat())
                    update(true, buttonHeld_);
                return true;
            }
        }
        return gz::gui::Plugin::eventFilter(object, event);
    }

protected:
    void LoadConfig(const tinyxml2::XMLElement* config) override
    {
        const auto* topic = config->FirstChildElement("lift_topic");
        publisher_ = node_.Advertise<gz::msgs::Boolean>(topic && topic->GetText() ? topic->GetText() : "/minione/lift");
        QCoreApplication::instance()->installEventFilter(this);
    }

private:
    void update(bool key, bool button)
    {
        const bool changed = (keyHeld_ || buttonHeld_) != (key || button);
        keyHeld_ = key;
        buttonHeld_ = button;
        if (!changed) return;
        gz::msgs::Boolean request;
        request.set_data(key || button);
        publisher_.Publish(request);
    }

    bool keyHeld_ = false;
    bool buttonHeld_ = false;
    gz::transport::Node node_;
    gz::transport::Node::Publisher publisher_;
};
} // namespace minione

GZ_ADD_PLUGIN(minione::MinioneShortcuts, gz::gui::Plugin)

#include "minione_shortcuts.moc"
