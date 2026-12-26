#include "mainwindow.h"
#include "controller.h"

#include <QApplication>

int main(int argc, char *argv[])
{
    QApplication app(argc, argv);

    controller control;
    control.loadDefaultConfig();

    MainWindow window(control);
    window.show();

    return app.exec();
}