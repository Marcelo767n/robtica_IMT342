// Pestaña «EGM»: supervisión y control del seguimiento en tiempo real (EGM, 4 ms) con visión.
// Lee /irb120/egm/estado (nodo irb120_egm) y /irb120/vision/estado (irb120_vision_seguimiento) y publica
// órdenes en /irb120/egm/orden. Se suscribe por su cuenta (no pasa por irb120_panel_rws).
#pragma once

#include <QElapsedTimer>
#include <QJsonObject>
#include <QString>
#include <QTimer>
#include <QWidget>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

class QComboBox;
class QLabel;
class QPushButton;
class QSlider;

namespace irb120_rviz_panel
{

class PestanaEgm : public QWidget
{
  Q_OBJECT

public:
  static constexpr const char * TOPICO_ESTADO = "/irb120/egm/estado";
  static constexpr const char * TOPICO_VISION = "/irb120/vision/estado";
  static constexpr const char * TOPICO_ORDEN = "/irb120/egm/orden";

  explicit PestanaEgm(QWidget * padre = nullptr);
  ~PestanaEgm() override;

  // Crea suscripciones y publicador en el nodo de RViz (se llama desde onInitialize del panel).
  void iniciar(rclcpp::Node::SharedPtr nodo);

private:
  void recibir(const QJsonObject & cuerpo, bool esEgm);
  void refrescar();
  void vigilar();
  void publicarOrden(const QString & accion, const QJsonValue & valor = QJsonValue());

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subEgm_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subVision_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pubOrden_;

  QJsonObject egm_;
  QJsonObject vision_;
  QElapsedTimer ultimoEgm_;
  QElapsedTimer ultimaVision_;
  QTimer vigilancia_;
  QTimer pausaVelocidad_;
  bool egmVigente_ = false;
  bool visionVigente_ = false;
  bool activo_ = false;
  bool retenido_ = false;

  QLabel * estado_;
  QLabel * hz_;
  QLabel * latencia_;
  QLabel * paquetes_;
  QLabel * retencion_;
  QLabel * motivo_;
  QLabel * error_;
  QLabel * velocidad_;
  QLabel * fuente_;
  QLabel * edad_;
  QLabel * rapid_;
  QLabel * visionFuente_;
  QLabel * visionDetectado_;
  QLabel * visionMensaje_;
  QPushButton * activar_;
  QPushButton * retener_;
  QSlider * deslizador_;
  QLabel * valorVelocidad_;
  QComboBox * fuenteCombo_;
};

}  // namespace irb120_rviz_panel
