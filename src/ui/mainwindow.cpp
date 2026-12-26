#include "mainwindow.h"
#include "ui_mainwindow.h"

#include <QMessageBox>
#include <QFileDialog>

MainWindow::MainWindow(controller &control, QWidget *parent)
    : QMainWindow(parent)
    , ui(new Ui::MainWindow)
    , control(control)
{
    ui->setupUi(this);

    ui->input_params_le1->setText(QString::number(static_cast<double>(control.get_H_0())));
    ui->input_params_le2->setText(QString::number(static_cast<double>(control.get_m_0())));
    ui->input_params_le3->setText(QString::number(static_cast<double>(control.get_V_0())));
    ui->input_params_le4->setText(QString::number(static_cast<double>(control.get_f())));
    ui->input_params_le5->setText(QString::number(static_cast<double>(control.get_dt())));
    ui->input_params_le6->setText(QString::number(static_cast<double>(control.get_P_max())));
    ui->input_params_le7->setText(QString::number(static_cast<double>(control.get_g())));

    connect(ui->input_buttons_pb, &QPushButton::clicked, this, [this]() {
        bool ok[7];

        long double H_0 = ui->input_params_le1->text().toDouble(&ok[0]);
        long double m_0 = ui->input_params_le2->text().toDouble(&ok[1]);
        long double V_0 = ui->input_params_le3->text().toDouble(&ok[2]);
        long double f = ui->input_params_le4->text().toDouble(&ok[3]);
        long double dt = ui->input_params_le5->text().toDouble(&ok[4]);
        long double P_max = ui->input_params_le6->text().toDouble(&ok[5]);
        long double g = ui->input_params_le7->text().toDouble(&ok[6]);

        for (bool valid : ok) {
            if (!valid) {
                QMessageBox::warning(this, "Ошибка", "Проверьте введённые значения.");
                return;
            }
        }

        if (this->control.saveConfig(H_0, V_0, m_0, f, g, P_max, dt)) {
            QMessageBox::information(this, "Сохранение", "Настройки сохранены.");
        } else {
            QMessageBox::warning(this, "Ошибка", "Не удалось сохранить настройки.");
        }
    });


    connect(ui->input_title_pb, &QPushButton::clicked, this, [this]() {
        QString path = QFileDialog::getOpenFileName(
            this,
            "Открыть конфигурацию",
            QCoreApplication::applicationDirPath(),
            "JSON files (*.json);;All files (*)"
            );

        if (path.isEmpty()) {
            return;
        }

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
    });
}

MainWindow::~MainWindow()
{
    delete ui;
}