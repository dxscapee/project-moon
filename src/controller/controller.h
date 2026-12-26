#ifndef CONTROLLER_H
#define CONTROLLER_H

#include <QString>

class controller
{
private:
    long double H_0;
    long double V_0;
    long double m_0;
    long double f;
    long double g;
    long double P_max;
    long double dt;

public:
    controller();

    bool loadDefaultConfig();
    bool loadConfig(const QString &path);

    long double get_H_0() const { return H_0; }
    long double get_V_0() const { return V_0; }
    long double get_m_0() const { return m_0; }
    long double get_f() const { return f; }
    long double get_g() const { return g; }
    long double get_P_max() const { return P_max; }
    long double get_dt() const { return dt; }

    bool saveConfig(const long double H_0, const long double V_0,
                    const long double m_0, const long double f,
                    const long double g, const long double P_max,
                    const long double dt);


};

#endif // CONTROLLER_H