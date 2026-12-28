#ifndef MAINWINDOW_H
#define MAINWINDOW_H

#include <QMainWindow>
#include <array>
#include <cstddef>
#include <memory>
#include <optional>

#include "controller.h"
#include "imitation.h"

class QTimer;

QT_BEGIN_NAMESPACE
namespace Ui {
class MainWindow;
}
QT_END_NAMESPACE

class MainWindow : public QMainWindow
{
    Q_OBJECT

public:
    explicit MainWindow(controller &control, QWidget *parent = nullptr);
    ~MainWindow();

private:
    using Config = std::array<long double, 7>;

    Config currentConfig() const;
    bool hasValidConfig(const Config &config) const;
    bool runForecast();
    void startSimulation();
    void resetSimulation();
    void simulationStep();
    void finishSimulation();

    Ui::MainWindow *ui;
    controller &control;
    QTimer *simulation_timer;

    std::optional<Config> forecast_config;
    long double forecast_t_on = -1.0L;

    std::unique_ptr<imitation> rk4_model;
    std::unique_ptr<imitation> euler_model;
    std::size_t simulation_steps = 0;
    static constexpr std::size_t max_simulation_steps = 1000000;

    bool simulation_paused = false;
    bool simulation_completed = false;
    bool rk4_active = false;
    bool euler_active = false;
};

#endif // MAINWINDOW_H
