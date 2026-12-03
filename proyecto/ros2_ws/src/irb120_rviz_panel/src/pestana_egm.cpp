#include "pestana_egm.hpp"

#include <QAbstractItemView>
#include <QComboBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QJsonDocument>
#include <QJsonValue>
#include <QLabel>
#include <QMetaObject>
#include <QPushButton>
#include <QSlider>
#include <QVBoxLayout>

#include <cmath>

#include "json_util.hpp"

namespace irb120_rviz_panel
{

namespace
{
const QString GRIS = QStringLiteral("color:#6b7280;");
const QString ROJO = QStringLiteral("color:#b91c1c; font-weight:bold;");
const QString VERDE = QStringLiteral("color:#15803d; font-weight:bold;");

// Número con `decimales`, o «—» si falta o no es finito.
QString numero(const QJsonValue & valor, int decimales, const QString & unidad = QString())
{
  if (!valor.isDouble() || !std::isfinite(valor.toDouble())) {
    return QStringLiteral("—");
  }
  return QString::number(valor.toDouble(), 'f', decimales) + unidad;
}

QString entero(const QJsonValue & valor)
{
  if (!valor.isDouble() || !std::isfinite(valor.toDouble())) {
    return QStringLiteral("—");
  }
  return QString::number(static_cast<qlonglong>(valor.toDouble()));
}

QGroupBox * grupo(const QString & titulo, QLayout * capa)
{
  auto * caja = new QGroupBox(titulo);
  caja->setLayout(capa);
  return caja;
}
}  // namespace

PestanaEgm::PestanaEgm(QWidget * padre)
: QWidget(padre)
{
  auto * raiz = new QVBoxLayout(this);
  raiz->setContentsMargins(4, 4, 4, 4);

  estado_ = new QLabel;
  estado_->setAlignment(Qt::AlignCenter);
  hz_ = new QLabel;
  hz_->setAlignment(Qt::AlignCenter);
  auto * capaEnlace = new QVBoxLayout;
  capaEnlace->addWidget(estado_);
  capaEnlace->addWidget(hz_);
  latencia_ = new QLabel;
  paquetes_ = new QLabel;
  auto * formEnlace = new QFormLayout;
  formEnlace->setVerticalSpacing(2);
  formEnlace->addRow(QStringLiteral("Latencia:"), latencia_);
  formEnlace->addRow(QStringLiteral("Paquetes / perdidos:"), paquetes_);
  capaEnlace->addLayout(formEnlace);
  raiz->addWidget(grupo(QStringLiteral("Enlace EGM"), capaEnlace));

  retencion_ = new QLabel;
  motivo_ = new QLabel;
  motivo_->setWordWrap(true);
  error_ = new QLabel;
  velocidad_ = new QLabel;
  fuente_ = new QLabel;
  edad_ = new QLabel;
  rapid_ = new QLabel;
  rapid_->setWordWrap(true);
  auto * formSeg = new QFormLayout;
  formSeg->setVerticalSpacing(2);
  formSeg->addRow(QStringLiteral("Retenido:"), retencion_);
  formSeg->addRow(QStringLiteral("Motivo:"), motivo_);
  formSeg->addRow(QStringLiteral("Error de seguimiento:"), error_);
  formSeg->addRow(QStringLiteral("Velocidad:"), velocidad_);
  formSeg->addRow(QStringLiteral("Fuente (EGM):"), fuente_);
  formSeg->addRow(QStringLiteral("Edad del objetivo:"), edad_);
  formSeg->addRow(QStringLiteral("RAPID:"), rapid_);
  auto * capaSeg = new QVBoxLayout;
  capaSeg->addLayout(formSeg);
  raiz->addWidget(grupo(QStringLiteral("Seguimiento"), capaSeg));

  visionFuente_ = new QLabel;
  visionDetectado_ = new QLabel;
  visionMensaje_ = new QLabel;
  visionMensaje_->setWordWrap(true);
  auto * formVis = new QFormLayout;
  formVis->setVerticalSpacing(2);
  formVis->addRow(QStringLiteral("Fuente:"), visionFuente_);
  formVis->addRow(QStringLiteral("Objetivo:"), visionDetectado_);
  formVis->addRow(QStringLiteral("Mensaje:"), visionMensaje_);
  auto * capaVis = new QVBoxLayout;
  capaVis->addLayout(formVis);
  raiz->addWidget(grupo(QStringLiteral("Visión"), capaVis));

  activar_ = new QPushButton;
  retener_ = new QPushButton;
  auto * filaBotones = new QHBoxLayout;
  filaBotones->addWidget(activar_);
  filaBotones->addWidget(retener_);
  deslizador_ = new QSlider(Qt::Horizontal);
  deslizador_->setRange(1, 100);   // misma escala que el panel: 100 % = 60 °/s
  deslizador_->setValue(10);
  valorVelocidad_ = new QLabel(QStringLiteral("10 %"));
  valorVelocidad_->setMinimumWidth(40);
  auto * filaVel = new QHBoxLayout;
  filaVel->addWidget(new QLabel(QStringLiteral("Velocidad:")));
  filaVel->addWidget(deslizador_, 1);
  filaVel->addWidget(valorVelocidad_);
  fuenteCombo_ = new QComboBox;
  fuenteCombo_->addItem(QStringLiteral("Simulado"), QStringLiteral("simulado"));
  fuenteCombo_->addItem(QStringLiteral("Marcador (cámara)"), QStringLiteral("marcador"));
  fuenteCombo_->addItem(QStringLiteral("Manual (Publish Point)"), QStringLiteral("manual"));
  auto * filaFuente = new QHBoxLayout;
  filaFuente->addWidget(new QLabel(QStringLiteral("Fuente del objetivo:")));
  filaFuente->addWidget(fuenteCombo_, 1);
  auto * capaControl = new QVBoxLayout;
  capaControl->addLayout(filaBotones);
  capaControl->addLayout(filaVel);
  capaControl->addLayout(filaFuente);
  raiz->addWidget(grupo(QStringLiteral("Control EGM"), capaControl));

  auto * ayuda = new QLabel(QStringLiteral(
      "<b>La seguridad real es el habilitador del FlexPendant y el paro de emergencia</b>, no este panel. "
      "Empezar siempre con <code>brazo egm --simulado</code> y velocidad baja."));
  ayuda->setWordWrap(true);
  ayuda->setStyleSheet(QStringLiteral(
      "border-left:4px solid #b91c1c; padding:4px 6px; background:rgba(185,28,28,0.08);"));
  raiz->addWidget(ayuda);
  raiz->addStretch(1);

  connect(activar_, &QPushButton::clicked, this, [this]() {
      publicarOrden(activo_ ? QStringLiteral("desactivar") : QStringLiteral("activar"));
    });
  connect(retener_, &QPushButton::clicked, this, [this]() {
      // el botón sigue a la retención MANUAL (orden del operador), no a la espera normal sin orden
      publicarOrden(retener_->property("manual").toBool() ? QStringLiteral("soltar") : QStringLiteral("retener"));
    });
  // La velocidad se publica 250 ms después del último cambio (no a cada píxel del deslizador).
  pausaVelocidad_.setSingleShot(true);
  pausaVelocidad_.setInterval(250);
  connect(&pausaVelocidad_, &QTimer::timeout, this, [this]() {
      publicarOrden(QStringLiteral("velocidad"), deslizador_->value());
    });
  connect(deslizador_, &QSlider::valueChanged, this, [this](int v) {
      valorVelocidad_->setText(QStringLiteral("%1 %").arg(v));
      pausaVelocidad_.start();
    });
  connect(fuenteCombo_, QOverload<int>::of(&QComboBox::activated), this, [this](int i) {
      publicarOrden(QStringLiteral("fuente"), fuenteCombo_->itemData(i).toString());
    });

  vigilancia_.setInterval(500);
  connect(&vigilancia_, &QTimer::timeout, this, &PestanaEgm::vigilar);
  refrescar();
}

PestanaEgm::~PestanaEgm()
{
  subEgm_.reset();
  subVision_.reset();
  pubOrden_.reset();
}

void PestanaEgm::iniciar(rclcpp::Node::SharedPtr nodo)
{
  pubOrden_ = nodo->create_publisher<std_msgs::msg::String>(TOPICO_ORDEN, 10);
  // El ejecutor de RViz puede no ser el hilo de la GUI: entregar siempre en cola.
  const auto entregar = [this](const std_msgs::msg::String & mensaje, bool esEgm) {
      const QByteArray datos = QByteArray::fromStdString(mensaje.data);
      QMetaObject::invokeMethod(this, [this, datos, esEgm]() {
          QJsonParseError error{};
          const QJsonDocument documento = QJsonDocument::fromJson(datos, &error);
          if (error.error != QJsonParseError::NoError || !documento.isObject()) {
            return;
          }
          recibir(documento.object(), esEgm);
        }, Qt::QueuedConnection);
    };
  subEgm_ = nodo->create_subscription<std_msgs::msg::String>(
    TOPICO_ESTADO, 10,
    [entregar](std_msgs::msg::String::ConstSharedPtr m) {entregar(*m, true);});
  subVision_ = nodo->create_subscription<std_msgs::msg::String>(
    TOPICO_VISION, 10,
    [entregar](std_msgs::msg::String::ConstSharedPtr m) {entregar(*m, false);});
  vigilancia_.start();
}

void PestanaEgm::publicarOrden(const QString & accion, const QJsonValue & valor)
{
  if (!pubOrden_) {
    return;
  }
  QJsonObject cuerpo{{QStringLiteral("accion"), accion}};
  if (!valor.isNull() && !valor.isUndefined()) {
    cuerpo.insert(QStringLiteral("valor"), valor);
  }
  std_msgs::msg::String mensaje;
  mensaje.data = QJsonDocument(cuerpo).toJson(QJsonDocument::Compact).toStdString();
  pubOrden_->publish(mensaje);
}

void PestanaEgm::recibir(const QJsonObject & cuerpo, bool esEgm)
{
  if (esEgm) {
    egm_ = cuerpo;
    ultimoEgm_.start();
    egmVigente_ = true;
  } else {
    vision_ = cuerpo;
    ultimaVision_.start();
    visionVigente_ = true;
  }
  refrescar();
}

void PestanaEgm::vigilar()
{
  bool cambio = false;
  if (egmVigente_ && ultimoEgm_.isValid() && ultimoEgm_.elapsed() > 2000) {
    egmVigente_ = false;
    cambio = true;
  }
  if (visionVigente_ && ultimaVision_.isValid() && ultimaVision_.elapsed() > 2000) {
    visionVigente_ = false;
    cambio = true;
  }
  if (cambio) {
    refrescar();
  }
}

void PestanaEgm::refrescar()
{
  const QString sinDatos = QStringLiteral("—");
  // ---- Visión
  if (!visionVigente_) {
    visionFuente_->setText(sinDatos);
    visionDetectado_->setText(QStringLiteral("sin datos"));
    visionMensaje_->setText(QStringLiteral("No llega %1 (¿corre irb120_vision_seguimiento?)").arg(TOPICO_VISION));
    for (QLabel * l : {visionFuente_, visionDetectado_, visionMensaje_}) {
      l->setStyleSheet(GRIS);
    }
  } else {
    visionFuente_->setText(texto(vision_.value("fuente")));
    const bool detectado = vision_.value("detectado").toBool();
    visionDetectado_->setText(detectado ?
      QStringLiteral("detectado · %1 Hz").arg(numero(vision_.value("hz"), 1)) : QStringLiteral("sin objetivo"));
    visionMensaje_->setText(texto(vision_.value("mensaje"), QString()));
    visionFuente_->setStyleSheet(QString());
    visionDetectado_->setStyleSheet(detectado ? VERDE : ROJO);
    visionMensaje_->setStyleSheet(QString());
  }

  // ---- EGM
  const QString fuenteSel = visionVigente_ ? vision_.value("fuente").toString() :
    egm_.value("fuente").toString();
  if (!egmVigente_) {
    estado_->setText(QStringLiteral("sin datos"));
    estado_->setStyleSheet(QStringLiteral(
        "background:#6b7280; color:white; font-weight:bold; font-size:16px; padding:4px 8px; border-radius:4px;"));
    hz_->setText(QStringLiteral("— Hz"));
    hz_->setStyleSheet(QStringLiteral("font-size:28px; font-weight:bold;") + GRIS);
    for (QLabel * l : {latencia_, paquetes_, retencion_, motivo_, error_, velocidad_, fuente_, edad_, rapid_}) {
      l->setText(sinDatos);
      l->setStyleSheet(GRIS);
    }
    activo_ = false;
    retenido_ = false;
    activar_->setText(QStringLiteral("Activar EGM"));
    retener_->setText(QStringLiteral("Retener"));
  } else {
    const QJsonValue enlace = egm_.value("enlace");
    const bool enlaceBien = enlace.isBool() ? enlace.toBool() : enlace.toString() == QLatin1String("ok");
    activo_ = egm_.value("activo").toBool();
    retenido_ = egm_.value("retenido").toBool();
    const QString fondo = !activo_ ? QStringLiteral("#6b7280") : enlaceBien ? QStringLiteral("#15803d") :
      QStringLiteral("#b91c1c");
    estado_->setText(QStringLiteral("%1 · enlace %2").arg(
        activo_ ? QStringLiteral("ACTIVO") : QStringLiteral("inactivo"), texto(enlace)));
    estado_->setStyleSheet(QStringLiteral(
        "background:%1; color:white; font-weight:bold; font-size:16px; padding:4px 8px; border-radius:4px;")
      .arg(fondo));
    hz_->setText(QStringLiteral("%1 Hz").arg(numero(egm_.value("hz"), 0)));
    hz_->setStyleSheet(QStringLiteral("font-size:28px; font-weight:bold;"));
    latencia_->setText(numero(egm_.value("latencia_ms"), 1, QStringLiteral(" ms")));
    const double perdidos = egm_.value("perdidos").toDouble();
    paquetes_->setText(QStringLiteral("%1 / %2").arg(entero(egm_.value("paquetes")), entero(egm_.value("perdidos"))));
    const double totales = egm_.value("paquetes").toDouble();
    paquetes_->setStyleSheet(totales > 0 && perdidos / totales > 0.01 ? ROJO : QString());   // > 1 % perdidos
    // «En espera» = sin orden en curso: el robot mantiene su postura (normal, no es una falla).
    const bool espera = egm_.value("en_espera").toBool();
    retencion_->setText(!retenido_ ? QStringLiteral("no") : espera ? QStringLiteral("en espera") : QStringLiteral("SÍ"));
    retencion_->setStyleSheet(!retenido_ ? QString() : espera ? GRIS : ROJO);
    const QString motivo = egm_.value("motivo_retencion").toString();
    motivo_->setText(motivo.isEmpty() ? QStringLiteral("—")
                     : espera ? QStringLiteral("sin orden en curso: mantiene la postura") : motivo);
    motivo_->setStyleSheet(motivo.isEmpty() ? QString() : espera ? GRIS : ROJO);
    error_->setText(numero(egm_.value("error_seguimiento_deg"), 2, QStringLiteral(" °")));
    velocidad_->setText(numero(egm_.value("velocidad_pct"), 0, QStringLiteral(" %")));
    fuente_->setText(texto(egm_.value("fuente")));
    const double edad = egm_.value("objetivo_edad_s").toDouble(-1.0);
    edad_->setText(numero(egm_.value("objetivo_edad_s"), 2, QStringLiteral(" s")));
    edad_->setStyleSheet(edad > 0.3 ? ROJO : QString());
    rapid_->setText(texto(egm_.value("rapid")));
    for (QLabel * l : {error_, velocidad_, fuente_, rapid_, latencia_}) {
      l->setStyleSheet(QString());
    }
    activar_->setText(activo_ ? QStringLiteral("Desactivar") : QStringLiteral("Activar EGM"));
    const bool manual = egm_.value("retenido_manual").toBool();
    retener_->setProperty("manual", manual);
    retener_->setText(manual ? QStringLiteral("Soltar") : QStringLiteral("Retener"));
    // El deslizador sigue al valor del nodo salvo que el operador lo esté moviendo.
    const QJsonValue vel = egm_.value("velocidad_pct");
    if (vel.isDouble() && !deslizador_->isSliderDown() && !pausaVelocidad_.isActive()) {
      const int v = qBound(deslizador_->minimum(), static_cast<int>(std::lround(vel.toDouble())),
          deslizador_->maximum());
      if (v != deslizador_->value()) {
        deslizador_->blockSignals(true);
        deslizador_->setValue(v);
        deslizador_->blockSignals(false);
        valorVelocidad_->setText(QStringLiteral("%1 %").arg(v));
      }
    }
  }
  activar_->setEnabled(egmVigente_);
  retener_->setEnabled(egmVigente_);
  deslizador_->setEnabled(egmVigente_);
  fuenteCombo_->setEnabled(egmVigente_ || visionVigente_);
  const int i = fuenteCombo_->findData(fuenteSel);
  if (i >= 0 && !fuenteCombo_->view()->isVisible()) {
    fuenteCombo_->setCurrentIndex(i);
  }
  activar_->setStyleSheet(egmVigente_ && !activo_ ?
    QStringLiteral("QPushButton{background:#15803d; color:white; font-weight:bold; padding:6px;}") : QString());
}

}  // namespace irb120_rviz_panel
