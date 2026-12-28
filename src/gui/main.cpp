#include "window.hpp"
int main(int argc, char **argv) {
    QApplication app(argc, argv);
    app.setStyle("Fusion");
    Window window;
    window.show();
    return app.exec();
}
