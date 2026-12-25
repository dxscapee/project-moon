#include "imitation.h"
#include <cmath>
#include <iostream>
#include <limits>


// Метод Эйлера с учётом включения двигателя и событий внутри шага
void imitation::euler_step()
{
    if (finished)
        return;

    // Проверка валидности данных
    if (!std::isfinite(H_curr) || !std::isfinite(V_curr) ||
        !std::isfinite(m_curr) || !std::isfinite(t_curr) ||
        !std::isfinite(dt) || !std::isfinite(f) ||
        !std::isfinite(P_max) || !std::isfinite(g) ||
        !std::isfinite(t_on) ||
        m_curr <= 0.0L || dt <= 0.0L || f < 0.0L ||
        P_max < 0.0L || g <= 0.0L || t_on < 0.0L) {
        finished = true;
        return;
    }

    if (H_curr <= 0.0L) {
        H_curr = 0.0L;
        finished = true;
        return;
    }

    long double step_dt = dt;

    // Не пересекаем момент включения двигателя одним шагом
    if (t_curr < t_on && t_curr + step_dt > t_on)
        step_dt = t_on - t_curr;

    if (step_dt <= 0.0L) {
        finished = true;
        return;
    }

    const bool engine_on = (t_curr >= t_on);
    const long double H_start = H_curr;
    const long double V_start = V_curr;
    const long double m_start = m_curr;

    // Если за шаг масса станет неположительной, продолжать расчёт нельзя
    if (engine_on && m_start - f * step_dt <= 0.0L) {
        finished = true;
        return;
    }

    const long double a = engine_on ? P_max / m_start - g : -g;
    const long double H_next = H_start + V_start * step_dt;
    const long double V_next = V_start + a * step_dt;
    const long double m_next = engine_on ? m_start - f * step_dt : m_start;

    if (!std::isfinite(H_next) || !std::isfinite(V_next) || !std::isfinite(m_next) || m_next <= 0.0L) {
        finished = true;
        return;
    }

    // Время возможного касания поверхности в рамках шага Эйлера
    long double tau_contact = -1.0L;
    if (H_next <= 0.0L && V_start < 0.0L) {
        tau_contact = -H_start / V_start;
    }

    // Время возможной остановки снижения
    long double tau_stop = -1.0L;
    if (V_start < 0.0L && V_next >= 0.0L && a > 0.0L)
        tau_stop = -V_start / a;

    // Обрабатываем то событие, которое произошло раньше
    if (tau_contact >= 0.0L && (tau_stop < 0.0L || tau_contact <= tau_stop)) {
        t_curr += tau_contact;
        H_curr = 0.0L;
        V_curr = V_start + a * tau_contact;
        m_curr = engine_on ? m_start - f * tau_contact : m_start;
        finished = true;
        return;
    }

    if (tau_stop >= 0.0L && tau_stop <= step_dt) {
        // В явном методе Эйлера высота на этом шаге обновляется через V_start
        H_curr = H_start + V_start * tau_stop;
        V_curr = 0.0L;
        m_curr = engine_on ? m_start - f * tau_stop : m_start;
        t_curr += tau_stop;
        finished = true;
        return;
    }

    H_curr = H_next;
    V_curr = V_next;
    m_curr = m_next;
    t_curr += step_dt;
}


// Один шаг RK4 с обработкой остановки и касания поверхности
void imitation::RK4()
{
    if (finished)
        return;

    if (!std::isfinite(H_curr) || !std::isfinite(V_curr) ||
        !std::isfinite(m_curr) || !std::isfinite(t_curr) ||
        !std::isfinite(dt) || !std::isfinite(f) ||
        !std::isfinite(P_max) || !std::isfinite(g) ||
        !std::isfinite(t_on) ||
        m_curr <= 0.0L || dt <= 0.0L || f < 0.0L ||
        P_max < 0.0L || g <= 0.0L || t_on < 0.0L) {
        finished = true;
        return;
    }

    if (H_curr <= 0.0L) {
        H_curr = 0.0L;
        finished = true;
        return;
    }

    long double step_dt = dt;

    // Не пересекаем момент включения двигателя одним шагом
    if (t_curr < t_on && t_curr + step_dt > t_on)
        step_dt = t_on - t_curr;

    if (step_dt <= 0.0L) {
        finished = true;
        return;
    }

    const long double H_start = H_curr;
    const long double V_start = V_curr;
    const long double m_start = m_curr;
    const long double t_start = t_curr;

    const bool engine_on = (t_curr >= t_on);

    // Проверяем, не закончится ли топливо в пределах шага
    bool fuel_will_run_out = false;

    if (engine_on && f > 0.0L &&
        m_start - f * step_dt <= 0.0L) {

        const long double burn_time = m_start / f;

        // Подходим к моменту исчерпания топлива,
        // не допуская нулевой или отрицательной массы
        step_dt = burn_time * (1.0L - 1e-12L);

        fuel_will_run_out = true;

        if (step_dt <= 0.0L || !std::isfinite(step_dt)) {
            finished = true;
            return;
        }
    }

    // Выполняем полный шаг методом RK4
    RK4(step_dt);

    if (finished)
        return;

    const long double H_next = H_curr;
    const long double V_next = V_curr;

    // Проверяем, произошло ли касание поверхности
    bool contact = (H_start > 0.0L && H_next <= 0.0L && V_start < 0.0L);

    // Проверяем остановку снижения
    const bool stop = (V_start < 0.0L && V_next >= 0.0L);

    long double tau_contact = step_dt;
    long double tau_stop = step_dt;

    // Сначала находим время остановки снижения
    if (stop) {
        long double left = 0.0L;
        long double right = step_dt;

        for (int j = 0; j < 80; ++j) {
            const long double middle = (left + right) / 2.0L;

            if (middle == left || middle == right)
                break;

            H_curr = H_start;
            V_curr = V_start;
            m_curr = m_start;
            t_curr = t_start;
            finished = false;

            RK4(middle);

            if (finished)
                return;

            if (V_curr < 0.0L)
                left = middle;
            else
                right = middle;
        }

        tau_stop = (left + right) / 2.0L;

        // Проверяем высоту непосредственно в момент остановки
        H_curr = H_start;
        V_curr = V_start;
        m_curr = m_start;
        t_curr = t_start;
        finished = false;

        RK4(tau_stop);

        if (finished)
            return;

        if (H_curr <= 0.0L)
            contact = true;
    }

    // Если касание произошло, уточняем его время
    if (contact) {
        long double left = 0.0L;
        long double right = stop ? tau_stop : step_dt;

        for (int j = 0; j < 80; ++j) {
            const long double middle = (left + right) / 2.0L;

            if (middle == left || middle == right)
                break;

            H_curr = H_start;
            V_curr = V_start;
            m_curr = m_start;
            t_curr = t_start;
            finished = false;

            RK4(middle);

            if (finished)
                return;

            if (H_curr > 0.0L)
                left = middle;
            else
                right = middle;
        }

        tau_contact = (left + right) / 2.0L;
    }

    // Выбираем событие, которое произошло раньше
    if (contact && (!stop || tau_contact <= tau_stop)) {
        H_curr = H_start;
        V_curr = V_start;
        m_curr = m_start;
        t_curr = t_start;
        finished = false;

        RK4(tau_contact);

        if (finished)
            return;

        H_curr = 0.0L;
        finished = true;
        return;
    }

    if (stop) {
        H_curr = H_start;
        V_curr = V_start;
        m_curr = m_start;
        t_curr = t_start;
        finished = false;

        RK4(tau_stop);

        if (finished)
            return;

        V_curr = 0.0L;
        finished = true;
        return;
    }

    // Если топливо закончилось, а посадка или остановка
    // не произошла, дальнейшее моделирование невозможно
    if (fuel_will_run_out)
        finished = true;
}

// Один шаг RK4 без обработки остановки и касания поверхности.
// Этот вариант используется внутри simulate_rk4() и для проверки событий.
void imitation::RK4(const long double step_dt)
{
    if (finished || step_dt <= 0.0L)
        return;

    if (!std::isfinite(step_dt) || !std::isfinite(t_curr) ||
        !std::isfinite(H_curr) || !std::isfinite(V_curr) ||
        !std::isfinite(m_curr) || !std::isfinite(f) ||
        !std::isfinite(P_max) || !std::isfinite(g) ||
        !std::isfinite(t_on) || m_curr <= 0.0L ||
        f < 0.0L || P_max < 0.0L || g <= 0.0L) {
        finished = true;
        return;
    }

    const bool engine_on = (t_curr >= t_on);

    const long double H_start = H_curr;
    const long double V_start = V_curr;
    const long double m_start = m_curr;

    // Проверяем массу до вычисления стадий, в которых используется P / m
    if (engine_on) {
        const long double m_end = m_start - f * step_dt;
        if (!std::isfinite(m_end) || m_end <= 0.0L) {
            finished = true;
            return;
        }
    }

    // Первая стадия RK4
    const long double k1 = V_start * step_dt;
    const long double l1 = (engine_on ? P_max / m_start - g : -g) * step_dt;
    const long double q1 = engine_on ? -f * step_dt : 0.0L;

    // Вторая стадия RK4
    const long double m2 = m_start + q1 / 2.0L;
    if (!std::isfinite(m2) || m2 <= 0.0L) {
        finished = true;
        return;
    }

    const long double k2 = (V_start + l1 / 2.0L) * step_dt;
    const long double l2 = (engine_on ? P_max / m2 - g : -g) * step_dt;
    const long double q2 = engine_on ? -f * step_dt : 0.0L;

    // Третья стадия RK4
    const long double m3 = m_start + q2 / 2.0L;
    if (!std::isfinite(m3) || m3 <= 0.0L) {
        finished = true;
        return;
    }

    const long double k3 = (V_start + l2 / 2.0L) * step_dt;
    const long double l3 = (engine_on ? P_max / m3 - g : -g) * step_dt;
    const long double q3 = engine_on ? -f * step_dt : 0.0L;

    // Четвёртая стадия RK4
    const long double m4 = m_start + q3;
    if (!std::isfinite(m4) || m4 <= 0.0L) {
        finished = true;
        return;
    }

    const long double k4 = (V_start + l3) * step_dt;
    const long double l4 = (engine_on ? P_max / m4 - g : -g) * step_dt;
    const long double q4 = engine_on ? -f * step_dt : 0.0L;

    const long double H_next = H_start + (k1 + 2.0L * k2 + 2.0L * k3 + k4) / 6.0L;
    const long double V_next = V_start + (l1 + 2.0L * l2 + 2.0L * l3 + l4) / 6.0L;
    const long double m_next = m_start + (q1 + 2.0L * q2 + 2.0L * q3 + q4) / 6.0L;

    if (!std::isfinite(H_next) || !std::isfinite(V_next) || !std::isfinite(m_next) || m_next <= 0.0L) {
        finished = true;
        return;
    }

    H_curr = H_next;
    V_curr = V_next;
    m_curr = m_next;
    t_curr += step_dt;

    if (!std::isfinite(t_curr))
        finished = true;
}


//========================== геттеры и сеттеры ==========================
long double imitation::get_t() const {
    return t_curr;
}

long double imitation::get_H() const {
    return H_curr;
}

long double imitation::get_V() const {
    return V_curr;
}

long double imitation::get_t_on() const {
    return t_on;
}

long double imitation::get_a() const
{
    if (t_curr < t_on)
        return -g;

    if (!std::isfinite(m_curr) || m_curr <= 0.0L)
        return -1.0L;

    return P_max / m_curr - g;
}


// Аналитическая высота для принятой модели переменной массы.
// До включения двигателя масса постоянна, после включения m(t) = m_0 - f * tau.
long double imitation::get_H_exact(const long double t) const
{
    if (!std::isfinite(t) || !std::isfinite(H_0) ||
        !std::isfinite(V_0) || !std::isfinite(m_0) ||
        !std::isfinite(f) || !std::isfinite(P_max) ||
        !std::isfinite(g) || !std::isfinite(t_on) ||
        m_0 <= 0.0L || f < 0.0L) {
        return -1.0L;
    }

    if (t <= t_on)
        return H_0 + V_0 * t - g * t * t / 2.0L;

    const long double H_on = H_0 + V_0 * t_on - g * t_on * t_on / 2.0L;
    const long double V_on = V_0 - g * t_on;
    const long double tau = t - t_on;

    // При нулевом расходе топлива масса постоянна
    if (f == 0.0L) {
        const long double a = P_max / m_0 - g;
        return H_on + V_on * tau + a * tau * tau / 2.0L;
    }

    const long double m_t = m_0 - f * tau;
    if (m_t <= 0.0L || !std::isfinite(m_t))
        return -1.0L;

    // Интегрирование ускорения P_max / m(t) - g
    const long double P_max_integ = (P_max / f) * (tau - (m_t / f) * std::log(m_0 / m_t));

    return H_on + V_on * tau + P_max_integ - g * tau * tau / 2.0L;
}

long double imitation::get_m_curr() const {
    return m_curr;
}

void imitation::set_t_on(long double my_t_on) {
    t_on = my_t_on;
}

bool imitation::is_finished() const {
    return finished;
}
//=======================================================================


// Симуляция с помощью RK4 для заданного времени включения двигателя
SimulationResult imitation::simulate_rk4(const std::size_t max_steps)
{
    finished = false;

    H_curr = H_0;
    V_curr = V_0;
    m_curr = m_0;
    t_curr = 0.0L;

    // Проверка начальных условий и параметров
    if (!std::isfinite(H_0) || !std::isfinite(V_0) ||
        !std::isfinite(m_0) || !std::isfinite(f) ||
        !std::isfinite(P_max) || !std::isfinite(g) ||
        !std::isfinite(dt) || !std::isfinite(t_on) ||
        H_0 <= 0.0L || m_0 <= 0.0L ||
        f < 0.0L || P_max < 0.0L ||
        g <= 0.0L || dt <= 0.0L ||
        t_on < 0.0L || max_steps == 0) {

        finished = true;
        return SimulationResult::Over;
        }

    const long double v_tolerance = 1e-3L;

    for (std::size_t i = 0; i < max_steps; ++i) {

        RK4();

        // Если симуляция завершилась, определяем причину
        if (finished) {

            if (!std::isfinite(H_curr) ||
                !std::isfinite(V_curr) ||
                !std::isfinite(m_curr) ||
                !std::isfinite(t_curr) ||
                m_curr <= 0.0L) {

                return SimulationResult::Over;
                }

            // Аппарат коснулся поверхности
            if (H_curr == 0.0L) {

                if (std::abs(V_curr) <= v_tolerance) {
                    V_curr = 0.0L;
                    return SimulationResult::Good;
                }

                return SimulationResult::Crashed;
            }

            // Аппарат остановился выше поверхности
            if (V_curr == 0.0L && H_curr > 0.0L)
                return SimulationResult::Stopped;

            // Некорректное завершение
            return SimulationResult::Over;
        }
    }

    // Превышено максимальное количество шагов
    finished = true;
    return SimulationResult::Over;
}


// Поиск времени включения двигателя методом бинарного поиска
long double imitation::find_t_on()
{
    const long double left = 5.0L;
    const long double right = 100.0L;

    if (!std::isfinite(H_0) || !std::isfinite(V_0) ||
        !std::isfinite(m_0) || !std::isfinite(f) ||
        !std::isfinite(P_max) || !std::isfinite(g) ||
        !std::isfinite(dt) ||
        H_0 <= 0.0L || m_0 <= 0.0L || f < 0.0L ||
        P_max < 0.0L || g <= 0.0L || dt <= 0.0L) {
        return -1.0L;
    }

    // Оцениваем максимальное время моделирования
    long double max_sim_time = right;

    if (f > 0.0L) {
        // При положительном расходе топлива время работы
        // двигателя ограничено временем полного расходования топлива.
        const long double burn_time = m_0 / f;

        if (!std::isfinite(burn_time))
            return -1.0L;

        max_sim_time += burn_time;
    }
    else {
        // При f == 0 масса постоянна,
        // ускорение после включения двигателя также постоянно.
        const long double a = P_max / m_0 - g;
        const long double V_on = V_0 - g * right;

        if (a <= 0.0L || V_on >= 0.0L)
            return -1.0L;

        const long double time_stop = -V_on / a;

        if (!std::isfinite(time_stop))
            return -1.0L;

        max_sim_time += time_stop;
    }

    max_sim_time += 1.0L;

    // Добавляем запас в два шага
    const long double steps_value = std::ceil(max_sim_time / dt) + 2.0L;

    if (!std::isfinite(steps_value) || steps_value < 1.0L || steps_value > static_cast<long double>(std::numeric_limits<std::size_t>::max()))
        return -1.0L;


    const std::size_t steps = static_cast<std::size_t>(steps_value);

    long double left_t = left;
    long double right_t = right;

    // Проверяем начальные границы поиска
    set_t_on(left_t);
    const SimulationResult left_result = simulate_rk4(steps);

    set_t_on(right_t);
    const SimulationResult right_result = simulate_rk4(steps);

    if (left_result != SimulationResult::Stopped ||
        right_result != SimulationResult::Crashed) {
        return -1.0L;
    }

    const long double time_tolerance = 1e-9L;

    // Бинарный поиск времени включения двигателя
    for (int i = 0; i < 80 && (right_t - left_t) > time_tolerance; ++i) {
        const long double middle_t = (left_t + right_t) / 2.0L;
        set_t_on(middle_t);
        const SimulationResult result = simulate_rk4(steps);

        // Повторно проверяем найденное время
        if (result == SimulationResult::Good) {
            set_t_on(middle_t);

            if (simulate_rk4(steps) == SimulationResult::Good)
                return middle_t;

            return -1.0L;
        }

        if (result == SimulationResult::Stopped)
            left_t = middle_t;
        else if (result == SimulationResult::Crashed)
            right_t = middle_t;
        else
            return -1.0L;
    }

    const long double result_t = (left_t + right_t) / 2.0L;
    set_t_on(result_t);

    if (simulate_rk4(steps) == SimulationResult::Good)
        return result_t;

    return -1.0L;
}
