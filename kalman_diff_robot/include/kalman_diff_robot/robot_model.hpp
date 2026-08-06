#include <Eigen/Dense>

class RobotModel
{
public:

    RobotModel();

    //===========================================
    // Modelo dinámico discretizado
    //===========================================

    const Eigen::Matrix<double,5,5>& getA() const;

    const Eigen::Matrix<double,5,2>& getB() const;

    //===========================================
    // Ruido del proceso
    //===========================================

    const Eigen::Matrix<double,5,5>& getQ() const;

    //===========================================
    // Modelo de observación
    //===========================================

    const Eigen::Matrix<double,5,5>& getOdomC() const;

    //===========================================
    // Ruido de medición
    //===========================================

    const Eigen::Matrix<double,5,5>& getOdomR() const;

private:

    //-------------------------------------------
    // Modelo lineal discretizado
    //-------------------------------------------

    Eigen::Matrix<double,5,5> A_;

    Eigen::Matrix<double,5,2> B_;

    //-------------------------------------------
    // Covarianzas
    //-------------------------------------------

    Eigen::Matrix<double,5,5> Q_;

    Eigen::Matrix<double,5,5> C_odom_;
    Eigen::Matrix<double,5,5> R_odom_;


};
