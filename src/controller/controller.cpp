#include "controller.h"

#include <cmath>
#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QJsonDocument>
#include <QJsonObject>
#include <QDebug>

controller::controller() {}

bool controller::loadDefaultConfig()
{
    QString path = QDir(QCoreApplication::applicationDirPath())
    .filePath("configs/default.json");

    return loadConfig(path);
}

bool controller::loadConfig(const QString &path)
{
    QFile file(path);

    if (!file.open(QIODevice::ReadOnly)) {
        qDebug() << "Cannot open config file:" << path;
        return false;
    }

    QJsonDocument document = QJsonDocument::fromJson(file.readAll());
    file.close();

    if (document.isNull() || !document.isObject()) {
        qDebug() << "Invalid JSON file";
        return false;
    }

    QJsonObject config = document.object();

    const QStringList keys = {
        "H_0", "V_0", "m_0", "f", "g", "P_max", "dt"
    };

    for (const QString &key : keys) {
        if (!config.contains(key) || !config.value(key).isDouble()) {
            qDebug() << "Invalid or missing parameter:" << key;
            return false;
        }
    }

    H_0 = config["H_0"].toDouble();
    V_0 = config["V_0"].toDouble();
    m_0 = config["m_0"].toDouble();
    f = config["f"].toDouble();
    g = config["g"].toDouble();
    P_max = config["P_max"].toDouble();
    dt = config["dt"].toDouble();

    qDebug() << "Configuration loaded:" << path;

    return true;
}


bool controller::saveConfig(const long double H_0, const long double V_0,
                            const long double m_0, const long double f,
                            const long double g, const long double P_max, const long double dt)
{
    // Проверяем значения
    if (!std::isfinite(H_0) || !std::isfinite(V_0) ||
        !std::isfinite(m_0) || !std::isfinite(f) ||
        !std::isfinite(g) || !std::isfinite(P_max) ||
        !std::isfinite(dt)) {
        qDebug() << "Invalid configuration values";
        return false;
    }

    QString path = QDir(QCoreApplication::applicationDirPath()).filePath("configs/default.json");

    QFile file(path);

    if (!file.open(QIODevice::WriteOnly)) {
        qDebug() << "Cannot save config file:" << path;
        return false;
    }

    QJsonObject config;
    config["H_0"] = static_cast<double>(H_0);
    config["V_0"] = static_cast<double>(V_0);
    config["m_0"] = static_cast<double>(m_0);
    config["f"] = static_cast<double>(f);
    config["g"] = static_cast<double>(g);
    config["P_max"] = static_cast<double>(P_max);
    config["dt"] = static_cast<double>(dt);

    file.write(QJsonDocument(config).toJson(QJsonDocument::Indented));
    file.close();

    this->H_0 = H_0;
    this->V_0 = V_0;
    this->m_0 = m_0;
    this->f = f;
    this->g = g;
    this->P_max = P_max;
    this->dt = dt;

    qDebug() << "Configuration saved";

    return true;
}
