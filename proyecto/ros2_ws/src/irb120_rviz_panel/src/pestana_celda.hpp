// Pestaña «Celda»: supervisión de la celda de clasificación de cajas y controles del lado robot.
// La mesa la gobierna el PLC/HMI; aquí solo se ve el estado y se publican órdenes de /irb120/celda/*.
// Se suscribe por su cuenta (no pasa por irb120_panel_rws).
#pragma once

#include <QElapsedTimer>
#include <QJsonObject>
#include <QMap>
#include <QString>
#include <QTimer>
#include <QWidget>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

class QComboBox;
class QLabel;
class QPushButton;

namespace irb120_rviz_panel
{

class PestanaCelda : public QWidget
{
  Q_OBJECT

public:
  static constexpr const char * TOPICO_ESTADO = "/irb120/celda/estado";
  static constexpr const char * TOPICO_ENTRADAS = "/irb120/celda/plc_entradas";
  static constexpr const char * TOPICO_ORDEN = "/irb120/celda/orden";
  static constexpr const char * TOPICO_COLOR_MANUAL = "/irb120/celda/color_manual";

  explicit PestanaCelda(QWidget * padre = nullptr);
  ~PestanaCelda() override;

  // Crea suscripciones y publicadores en el nodo de RViz (se llama desde onInitialize del panel).
  void iniciar(rclcpp::Node::SharedPtr nodo);

  // Pura (sin Qt GUI): color de fondo de la fase y nombre mostrado; útil para pruebas.
  static QString colorDeFase(const QString & fase);

private:
  void recibirEstado(const QJsonObject & estado);
  void recibirEntradas(const QJsonObject & entradas);
  void refrescar();
  void vigilar();
  void publicarOrden(const QString & accion, const QString & valor = QString());
  void publicarColor(const QString & resultado);
  void ponerLed(QLabel * led, int valor);
  void mostrarLeds();

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subEstado_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subEntradas_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pubOrden_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pubColor_;

  QJsonObject estado_;
  QJsonObject entradas_;
  QElapsedTimer ultimoEstado_;
  QTimer vigilancia_;
  bool vigente_ = false;
  bool habilitada_ = false;
  bool actualizandoCombo_ = false;

  QLabel * fase_;
  QLabel * detalle_;
  QLabel * enlace_;
  QMap<QString, QLabel *> ledsPlc_;
  QMap<QString, QLabel *> ledsRobot_;
  QLabel * listo_;
  QLabel * motivos_;
  QLabel * fuera_;
  QLabel * ciclico_;
  QLabel * resultado_;
  QLabel * contadores_;
  QLabel * falla_;
  QLabel * fuente_;
  QPushButton * habilitar_;
  QPushButton * acusar_;
  QComboBox * fuenteColor_;
  QLabel * espera_;
  QPushButton * negra_;
  QPushButton * blanca_;
  QPushButton * noSegura_;
};

}  // namespace irb120_rviz_panel
