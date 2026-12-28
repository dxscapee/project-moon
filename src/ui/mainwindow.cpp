#include "mainwindow.h"
#include "ui_mainwindow.h"

#include <QCoreApplication>
#include <QFileDialog>
#include <QMessageBox>
#include <QPushButton>
#include <QTimer>

#include <cmath>
#include <iomanip>
#include <iostream>

MainWindow::MainWindow(controller &control, QWidget *parent)
    : QMainWindow(parent)
    , ui(new Ui::MainWindow)
    , control(control)
    , simulation_timer(new QTimer(this))
{
    ui->setupUi(this);

    ui->input_params_le1->setText(QString::number(static_cast<double>(this->control.get_H_0())));
    ui->input_params_le2->setText(QString::number(static_cast<double>(this->control.get_m_0())));
    ui->input_params_le3->setText(QString::number(static_cast<double>(this->control.get_V_0())));
    ui->input_params_le4->setText(QString::number(static_cast<double>(this->control.get_f())));
    ui->input_params_le5->setText(QString::number(static_cast<double>(this->control.get_dt())));
    ui->input_params_le6->setText(QString::number(static_cast<double>(this->control.get_P_max())));
    ui->input_params_le7->setText(QString::number(static_cast<double>(this->control.get_g())));

    simulation_timer->setInterval(1);
    connect(simulation_timer, &QTimer::timeout, this, &MainWindow::simulationStep);

    connect(ui->input_buttons_pb, &QPushButton::clicked, this, [this]() {
        bool ok[7];

        const long double H_0 = ui->input_params_le1->text().toDouble(&ok[0]);
        const long double m_0 = ui->input_params_le2->text().toDouble(&ok[1]);
        const long double V_0 = ui->input_params_le3->text().toDouble(&ok[2]);
        const long double f = ui->input_params_le4->text().toDouble(&ok[3]);
        const long double dt = ui->input_params_le5->text().toDouble(&ok[4]);
        const long double P_max = ui->input_params_le6->text().toDouble(&ok[5]);
        const long double g = ui->input_params_le7->text().toDouble(&ok[6]);

        for (bool valid : ok) {
            if (!valid) {
                QMessageBox::warning(this, "Ошибка", "Проверьте введённые значения.");
                return;
            }
        }

        const Config config = {H_0, V_0, m_0, f, g, P_max, dt};
        if (!hasValidConfig(config)) {
            QMessageBox::warning(this, "Ошибка", "Проверьте диапазоны входных параметров.");
            return;
        }

        if (this->control.saveConfig(H_0, V_0, m_0, f, g, P_max, dt)) {
            forecast_config.reset();
            forecast_t_on = -1.0L;
            resetSimulation();
            QMessageBox::information(this, "Сохранение", "Настройки сохранены.");
        } else {
            QMessageBox::warning(this, "Ошибка", "Не удалось сохранить настройки.");
        }
    });

    connect(ui->input_title_pb, &QPushButton::clicked, this, [this]() {
        const QString path = QFileDialog::getOpenFileName(
            this,
            "Открыть конфигурацию",
            QCoreApplication::applicationDirPath(),
            "JSON files (*.json);;All files (*)"
            );

        if (path.isEmpty())
            return;

        if (!this->control.loadConfig(path)) {
            QMessageBox::warning(this, "Ошибка", "Не удалось загрузить конфигурацию.");
            return;
        }

        ui->input_params_le1->setText(QString::number(static_cast<double>(this->control.get_H_0())));
        ui->input_params_le2->setText(QString::number(static_cast<double>(this->control.get_m_0())));
        ui->input_params_le3->setText(QString::number(static_cast<double>(this->control.get_V_0())));
        ui->input_params_le4->setText(QString::number(static_cast<double>(this->control.get_f())));
        ui->input_params_le5->setText(QString::number(static_cast<double>(this->control.get_dt())));
        ui->input_params_le6->setText(QString::number(static_cast<double>(this->control.get_P_max())));
        ui->input_params_le7->setText(QString::number(static_cast<double>(this->control.get_g())));

        forecast_config.reset();
        forecast_t_on = -1.0L;
        resetSimulation();
    });

    connect(ui->launch_start_pb, &QPushButton::clicked, this, [this]() {
        if (simulation_paused) {
            simulation_paused = false;
            ui->launch_start_pb->setText("Начать");
            simulation_timer->start();
            std::cout << "Simulation continued" << std::endl;
            return;
        }

        if (simulation_timer->isActive())
            return;

        if (simulation_completed)
            resetSimulation();

        const Config config = currentConfig();
        if (!hasValidConfig(config)) {
            QMessageBox::warning(this, "Ошибка", "Активная конфигурация содержит некорректные параметры.");
            return;
        }

        if (!forecast_config || *forecast_config != config) {
            if (!runForecast())
                return;
            return;
        }

        startSimulation();
    });

    connect(ui->launch_hl_stop, &QPushButton::clicked, this, [this]() {
        if (!simulation_timer->isActive())
            return;

        // Останавливаем таймер сразу; следующий шаг уже не будет вызван.
        simulation_timer->stop();
        simulation_paused = true;
        ui->launch_start_pb->setText("Продолжить");

        std::cout << "========== SIMULATION PAUSED ==========" << std::endl;
        if (rk4_model) {
            std::cout << "Paused at t = "
                      << static_cast<double>(rk4_model->get_t()) << " s" << std::endl;
        }
        std::cout.flush();
    });

    connect(ui->launch_hl_reset, &QPushButton::clicked, this, [this]() {
        // Сначала полностью останавливаем текущий расчёт.
        simulation_timer->stop();
        simulation_paused = false;
        resetSimulation();

        std::cout << "========== SIMULATION RESTARTED ==========" << std::endl;

        const Config config = currentConfig();
        if (!hasValidConfig(config)) {
            QMessageBox::warning(this, "Ошибка", "Активная конфигурация содержит некорректные параметры.");
            return;
        }

        // Используем сохранённый прогноз, если конфигурация не менялась.
        if (!forecast_config || *forecast_config != config) {
            if (!runForecast())
                return;
        }

        // Новые объекты создаются с нулевого состояния, таймер запускается заново.
        startSimulation();
    });

    ui->launch_start_pb->setText("Проверить");
}

MainWindow::~MainWindow()
{
    simulation_timer->stop();
    delete ui;
}

MainWindow::Config MainWindow::currentConfig() const
{
    return {this->control.get_H_0(), this->control.get_V_0(), this->control.get_m_0(),
            this->control.get_f(), this->control.get_g(), this->control.get_P_max(), this->control.get_dt()};
}

bool MainWindow::hasValidConfig(const Config &config) const
{
    for (const long double value : config) {
        if (!std::isfinite(value))
            return false;
    }

    const auto &[H_0, V_0, m_0, f, g, P_max, dt] = config;
    return H_0 > 0.0L && m_0 > 0.0L && f >= 0.0L &&
           g > 0.0L && P_max >= 0.0L && dt > 0.0L && std::isfinite(V_0);
}

bool MainWindow::runForecast()
{
    const Config config = currentConfig();
    const auto &[H_0, V_0, m_0, f, g, P_max, dt] = config;

    std::cout << "========== FORECAST ==========" << std::endl;
    std::cout << "Searching for engine ignition time..." << std::endl;

    imitation forecast(H_0, V_0, m_0, f, P_max, g, dt);
    const long double t_on = forecast.find_t_on();

    if (t_on < 0.0L) {
        std::cout << "Forecast failed: t_on not found" << std::endl;
        QMessageBox::warning(this, "Прогноз", "Не удалось подобрать время включения двигателя.");
        return false;
    }

    forecast.set_t_on(t_on);
    const SimulationResult result = forecast.simulate_rk4(max_simulation_steps);

    std::cout << std::setprecision(10)
              << "Optimal t_on: " << static_cast<double>(t_on) << " s\n"
              << "Forecast result: ";

    if (result == SimulationResult::Good)
        std::cout << "Good\n";
    else if (result == SimulationResult::Crashed)
        std::cout << "Crashed\n";
    else if (result == SimulationResult::Stopped)
        std::cout << "Stopped\n";
    else
        std::cout << "Over\n";

    std::cout << "Final height: " << static_cast<double>(forecast.get_H()) << " m\n"
              << "Final velocity: " << static_cast<double>(forecast.get_V()) << " m/s\n";

    if (result != SimulationResult::Good) {
        std::cout << "Forecast failed: landing is not safe" << std::endl;
        QMessageBox::warning(this, "Прогноз", "Проверочная симуляция не подтвердила мягкую посадку.");
        return false;
    }

    forecast_config = config;
    forecast_t_on = t_on;
    ui->launch_start_pb->setText("Начать");
    std::cout << "Forecast successful. Press Start to begin simulation." << std::endl;
    return true;
}

void MainWindow::startSimulation()
{
    const Config config = currentConfig();
    const auto &[H_0, V_0, m_0, f, g, P_max, dt] = config;

    rk4_model = std::make_unique<imitation>(H_0, V_0, m_0, f, P_max, g, dt);
    euler_model = std::make_unique<imitation>(H_0, V_0, m_0, f, P_max, g, dt);
    rk4_model->set_t_on(forecast_t_on);
    euler_model->set_t_on(forecast_t_on);

    simulation_steps = 0;
    rk4_active = true;
    euler_active = true;
    simulation_paused = false;
    simulation_completed = false;

    std::cout << "========== SIMULATION STARTED ==========" << std::endl;
    std::cout << std::fixed << std::setprecision(3);
    ui->launch_start_pb->setText("Начать");
    simulation_timer->start();
}

void MainWindow::resetSimulation()
{
    simulation_timer->stop();
    rk4_model.reset();
    euler_model.reset();
    simulation_steps = 0;
    rk4_active = false;
    euler_active = false;
    simulation_paused = false;
    simulation_completed = false;
    ui->launch_start_pb->setText(
        forecast_config && *forecast_config == currentConfig() ? "Начать" : "Проверить"
        );
}

void MainWindow::simulationStep()
{
    if (!rk4_model || !euler_model) {
        simulation_timer->stop();
        return;
    }

    // Ровно один шаг за один timeout: GUI успевает обработать Stop и Restart
    // между шагами, поэтому кнопки не ждут завершения пачки итераций.
    if (rk4_active) {
        rk4_model->RK4();
        if (rk4_model->is_finished())
            rk4_active = false;
    }

    if (euler_active) {
        euler_model->euler_step();
        if (euler_model->is_finished())
            euler_active = false;
    }

    ++simulation_steps;

    std::cout << "Step: " << simulation_steps
              << " | t: " << static_cast<double>(rk4_model->get_t()) << ';'
              << static_cast<double>(euler_model->get_t())
              << " | H: " << static_cast<double>(rk4_model->get_H()) << ';'
              << static_cast<double>(euler_model->get_H())
              << " | V: " << static_cast<double>(rk4_model->get_V()) << ';'
              << static_cast<double>(euler_model->get_V())
              << " | m: " << static_cast<double>(rk4_model->get_m_curr()) << ';'
              << static_cast<double>(euler_model->get_m_curr()) << std::endl;

    if ((!rk4_active && !euler_active) || simulation_steps >= max_simulation_steps)
        finishSimulation();
}

void MainWindow::finishSimulation()
{
    simulation_timer->stop();
    simulation_paused = false;
    simulation_completed = true;

    std::cout << "========== FINAL RESULTS ==========" << std::endl;

    const long double exact_rk4 = rk4_model->get_H_exact(rk4_model->get_t());
    std::cout << "[RK4]\n"
              << "Time: " << static_cast<double>(rk4_model->get_t()) << " s\n"
              << "Height: " << static_cast<double>(rk4_model->get_H()) << " m\n"
              << "Final mass: " << static_cast<double>(rk4_model->get_m_curr()) << " kg\n"
              << "Final speed: " << static_cast<double>(rk4_model->get_V()) << " m/s\n";
    if (std::isfinite(exact_rk4) && exact_rk4 >= 0.0L)
        std::cout << "Absolute height error: "
                  << static_cast<double>(std::abs(rk4_model->get_H() - exact_rk4)) << " m\n";

    const long double exact_euler = euler_model->get_H_exact(euler_model->get_t());
    std::cout << "\n[EULER]\n"
              << "Time: " << static_cast<double>(euler_model->get_t()) << " s\n"
              << "Height: " << static_cast<double>(euler_model->get_H()) << " m\n"
              << "Final mass: " << static_cast<double>(euler_model->get_m_curr()) << " kg\n"
              << "Final speed: " << static_cast<double>(euler_model->get_V()) << " m/s\n";
    if (std::isfinite(exact_euler) && exact_euler >= 0.0L)
        std::cout << "Absolute height error: "
                  << static_cast<double>(std::abs(euler_model->get_H() - exact_euler)) << " m\n";

    std::cout << "==================================" << std::endl;
    std::cout.flush();

    if (simulation_steps >= max_simulation_steps && (rk4_active || euler_active))
        std::cout << "Simulation stopped: maximum number of steps reached" << std::endl;

    ui->launch_start_pb->setText("Начать");
}
