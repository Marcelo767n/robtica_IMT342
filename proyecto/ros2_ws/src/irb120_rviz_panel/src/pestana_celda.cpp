#include "pestana_celda.hpp"

#include <QComboBox>
#include <QFormLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QJsonArray>
#include <QJsonDocument>
#include <QLabel>
#include <QMetaObject>
#include <QPushButton>
#include <QRegularExpression>
#include <QVBoxLayout>
#include <QAbstractItemView>

#include "json_util.hpp"

namespace irb120_rviz_panel
{

namespace
{
const QStringList SENALES_PLC = {
  QStringLiteral("PLC_CajaEnLectura"), QStringLiteral("PLC_ModoCiclico"),
  QStringLiteral("PLC_ResultadoRecibido"), QStringLiteral("PLC_Emergencia")};
const QStringList SENALES_ROBOT = {
  QStringLiteral("RB_Listo"), QStringLiteral("RB_ResNegro"), QStringLiteral("RB_ResBlanco"),
  QStringLiteral("RB_ResNoSeguro"), QStringLiteral("RB_RetiroCompleto"), QStringLiteral("RB_FueraDeZona")};

// Valor de una señal: 1/0 o true/false; -1 si no hay dato.
int bit(const QJsonValue & valor)
{
  if (valor.isBool()) {
    return valor.toBool() ? 1 : 0;
  }
  if (valor.isDouble()) {
    return valor.toDouble() != 0.0 ? 1 : 0;
  }
  return -1;
}

// Primer objeto de la lista que traiga la clave; así «senales» manda y estado.plc/robot es respaldo.
int buscarBit(const QString & clave, const QList<QJsonObject> & fuentes)
{
  for (const QJsonObject & fuente : fuentes) {
    const int v = bit(fuente.value(clave));
    if (v >= 0) {
      return v;
    }
  }
  return -1;
}

QString siNo(int valor)
{
  return valor < 0 ? QStringLiteral("—") : valor ? QStringLiteral("sí") : QStringLiteral("no");
}

QString estiloFase(const QString & fondo)
{
  return QStringLiteral("background:%1; color:white; font-weight:bold; padding:4px 8px; border-radius:4px;")
         .arg(fondo);
}

QWidget * filaLeds(const QStringList & nombres, QMap<QString, QLabel *> & leds)
{
  auto * fila = new QWidget;
  auto * capa = new QGridLayout(fila);
  capa->setContentsMargins(0, 0, 0, 0);
  capa->setHorizontalSpacing(8);
  capa->setVerticalSpacing(1);
  int columna = 0;
  for (const QString & nombre : nombres) {
    auto * led = new QLabel;
    led->setFixedSize(16, 16);
    auto * rotulo = new QLabel(QString(nombre).remove(QRegularExpression("^(PLC|RB)_")));
    rotulo->setStyleSheet(QStringLiteral("font-size:9px;"));
    rotulo->setAlignment(Qt::AlignHCenter);
    capa->addWidget(led, 0, columna, Qt::AlignHCenter);
    capa->addWidget(rotulo, 1, columna, Qt::AlignHCenter);
    led->setToolTip(nombre);
    leds.insert(nombre, led);
    ++columna;
  }
  return fila;
}

QGroupBox * grupoCelda(const QString & titulo, QLayout * capa)
{
  auto * caja = new QGroupBox(titulo);
  caja->setLayout(capa);
  return caja;
}
}  // namespace

QString PestanaCelda::colorDeFase(const QString & fase)
{
  if (fase == QLatin1String("espera_caja")) {
    return QStringLiteral("#15803d");  // verde
  }
  if (fase == QLatin1String("lectura") || fase == QLatin1String("resultado") ||
    fase == QLatin1String("borrado"))
  {
    return QStringLiteral("#1d4ed8");  // azul
  }
  if (fase == QLatin1String("retiro")) {
    return QStringLiteral("#c2410c");  // naranja
  }
  if (fase == QLatin1String("emergencia") || fase == QLatin1String("falla") ||
    fase == QLatin1String("sin_enlace"))
  {
    return QStringLiteral("#b91c1c");  // rojo
  }
  return QStringLiteral("#6b7280");  // deshabilitada y desconocidas: gris
}

PestanaCelda::PestanaCelda(QWidget * padre)
: QWidget(padre)
{
  auto * raiz = new QVBoxLayout(this);
  raiz->setContentsMargins(4, 4, 4, 4);

  fase_ = new QLabel;
  fase_->setAlignment(Qt::AlignCenter);
  detalle_ = new QLabel;
  detalle_->setWordWrap(true);
  detalle_->setAlignment(Qt::AlignCenter);
  enlace_ = new QLabel;
  auto * capaFase = new QVBoxLayout;
  capaFase->addWidget(fase_);
  capaFase->addWidget(detalle_);
  capaFase->addWidget(enlace_);
  raiz->addWidget(grupoCelda(QStringLiteral("Fase de la celda"), capaFase));

  auto * capaSenales = new QVBoxLayout;
  capaSenales->addWidget(new QLabel(QStringLiteral("<b>PLC → robot</b>")));
  capaSenales->addWidget(filaLeds(SENALES_PLC, ledsPlc_));
  capaSenales->addWidget(new QLabel(QStringLiteral("<b>Robot → PLC</b>")));
  capaSenales->addWidget(filaLeds(SENALES_ROBOT, ledsRobot_));
  raiz->addWidget(grupoCelda(QStringLiteral("Señales PROFINET"), capaSenales));

  auto * formulario = new QFormLayout;
  formulario->setVerticalSpacing(2);
  listo_ = new QLabel;
  motivos_ = new QLabel;
  motivos_->setWordWrap(true);
  fuera_ = new QLabel;
  ciclico_ = new QLabel;
  resultado_ = new QLabel;
  contadores_ = new QLabel;
  falla_ = new QLabel;
  falla_->setWordWrap(true);
  fuente_ = new QLabel;
  formulario->addRow(QStringLiteral("RB_Listo:"), listo_);
  formulario->addRow(QStringLiteral("No listo por:"), motivos_);
  formulario->addRow(QStringLiteral("Fuera de zona:"), fuera_);
  formulario->addRow(QStringLiteral("Modo cíclico:"), ciclico_);
  formulario->addRow(QStringLiteral("Último resultado:"), resultado_);
  formulario->addRow(QStringLiteral("Contadores:"), contadores_);
  formulario->addRow(QStringLiteral("Falla:"), falla_);
  formulario->addRow(QStringLiteral("Fuente de color:"), fuente_);
  auto * capaDatos = new QVBoxLayout;
  capaDatos->addLayout(formulario);
  raiz->addWidget(grupoCelda(QStringLiteral("Estado"), capaDatos));

  habilitar_ = new QPushButton;
  acusar_ = new QPushButton(QStringLiteral("Acusar falla"));
  fuenteColor_ = new QComboBox;
  fuenteColor_->addItem(QStringLiteral("Manual (operador)"), QStringLiteral("manual"));
  fuenteColor_->addItem(QStringLiteral("Simulado"), QStringLiteral("simulado"));
  fuenteColor_->addItem(QStringLiteral("Cámara"), QStringLiteral("camara"));
  auto * filaBotones = new QHBoxLayout;
  filaBotones->addWidget(habilitar_);
  filaBotones->addWidget(acusar_);
  auto * filaFuente = new QHBoxLayout;
  filaFuente->addWidget(new QLabel(QStringLiteral("Fuente de color:")));
  filaFuente->addWidget(fuenteColor_, 1);
  auto * capaControl = new QVBoxLayout;
  capaControl->addLayout(filaBotones);
  capaControl->addLayout(filaFuente);
  raiz->addWidget(grupoCelda(QStringLiteral("Control de la celda"), capaControl));

  espera_ = new QLabel;
  espera_->setWordWrap(true);
  negra_ = new QPushButton(QStringLiteral("Negra"));
  blanca_ = new QPushButton(QStringLiteral("Blanca"));
  noSegura_ = new QPushButton(QStringLiteral("No segura"));
  auto * filaColor = new QHBoxLayout;
  filaColor->addWidget(negra_);
  filaColor->addWidget(blanca_);
  filaColor->addWidget(noSegura_);
  auto * capaColor = new QVBoxLayout;
  capaColor->addWidget(espera_);
  capaColor->addLayout(filaColor);
  raiz->addWidget(grupoCelda(QStringLiteral("Color manual (operador)"), capaColor));

  auto * ayuda = new QLabel(QStringLiteral(
      "<b>El PLC/HMI gobierna la mesa; el robot solo responde.</b> "
      "La seguridad real es el paro de emergencia físico y el habilitador del FlexPendant, "
      "no este panel."));
  ayuda->setWordWrap(true);
  ayuda->setStyleSheet(QStringLiteral(
      "border-left:4px solid #b91c1c; padding:4px 6px; background:rgba(185,28,28,0.08);"));
  raiz->addWidget(ayuda);
  raiz->addStretch(1);

  connect(habilitar_, &QPushButton::clicked, this, [this]() {
      publicarOrden(habilitada_ ? QStringLiteral("deshabilitar") : QStringLiteral("habilitar"));
    });
  connect(acusar_, &QPushButton::clicked, this, [this]() {publicarOrden(QStringLiteral("acusar"));});
  connect(fuenteColor_, QOverload<int>::of(&QComboBox::activated), this, [this](int i) {
      publicarOrden(QStringLiteral("fuente_color"), fuenteColor_->itemData(i).toString());
    });
  connect(negra_, &QPushButton::clicked, this, [this]() {publicarColor(QStringLiteral("negro"));});
  connect(blanca_, &QPushButton::clicked, this, [this]() {publicarColor(QStringLiteral("blanco"));});
  connect(noSegura_, &QPushButton::clicked, this, [this]() {publicarColor(QStringLiteral("no_seguro"));});

  vigilancia_.setInterval(500);
  connect(&vigilancia_, &QTimer::timeout, this, &PestanaCelda::vigilar);
  refrescar();
}

PestanaCelda::~PestanaCelda()
{
  subEstado_.reset();
  subEntradas_.reset();
  pubOrden_.reset();
  pubColor_.reset();
}

void PestanaCelda::iniciar(rclcpp::Node::SharedPtr nodo)
{
  pubOrden_ = nodo->create_publisher<std_msgs::msg::String>(TOPICO_ORDEN, 10);
  pubColor_ = nodo->create_publisher<std_msgs::msg::String>(TOPICO_COLOR_MANUAL, 10);
  // El ejecutor de RViz puede no ser el hilo de la GUI: entregar siempre en cola.
  const auto entregar = [this](const std_msgs::msg::String & mensaje, bool esEstado) {
      const QByteArray datos = QByteArray::fromStdString(mensaje.data);
      QMetaObject::invokeMethod(this, [this, datos, esEstado]() {
          QJsonParseError error{};
          const QJsonDocument documento = QJsonDocument::fromJson(datos, &error);
          if (error.error != QJsonParseError::NoError || !documento.isObject()) {
            return;
          }
          if (esEstado) {
            recibirEstado(documento.object());
          } else {
            recibirEntradas(documento.object());
          }
        }, Qt::QueuedConnection);
    };
  subEstado_ = nodo->create_subscription<std_msgs::msg::String>(
    TOPICO_ESTADO, 10,
    [entregar](std_msgs::msg::String::ConstSharedPtr m) {entregar(*m, true);});
  subEntradas_ = nodo->create_subscription<std_msgs::msg::String>(
    TOPICO_ENTRADAS, 10,
    [entregar](std_msgs::msg::String::ConstSharedPtr m) {entregar(*m, false);});
  vigilancia_.start();
}

void PestanaCelda::publicarOrden(const QString & accion, const QString & valor)
{
  if (!pubOrden_) {
    return;
  }
  QJsonObject cuerpo{{QStringLiteral("accion"), accion}};
  if (!valor.isEmpty()) {
    cuerpo.insert(QStringLiteral("valor"), valor);
  }
  std_msgs::msg::String mensaje;
  mensaje.data = QJsonDocument(cuerpo).toJson(QJsonDocument::Compact).toStdString();
  pubOrden_->publish(mensaje);
}

void PestanaCelda::publicarColor(const QString & resultado)
{
  if (!pubColor_) {
    return;
  }
  std_msgs::msg::String mensaje;
  mensaje.data = QJsonDocument(QJsonObject{{QStringLiteral("resultado"), resultado}})
    .toJson(QJsonDocument::Compact).toStdString();
  pubColor_->publish(mensaje);
}

void PestanaCelda::recibirEstado(const QJsonObject & estado)
{
  estado_ = estado;
  ultimoEstado_.start();
  vigente_ = true;
  refrescar();
}

void PestanaCelda::recibirEntradas(const QJsonObject & entradas)
{
  entradas_ = entradas;
  mostrarLeds();
}

void PestanaCelda::vigilar()
{
  if (vigente_ && ultimoEstado_.isValid() && ultimoEstado_.elapsed() > 2000) {
    vigente_ = false;
    refrescar();
  }
}

void PestanaCelda::ponerLed(QLabel * led, int valor)
{
  const QString color = !vigente_ || valor < 0 ? QStringLiteral("#9ca3af") :
    valor ? QStringLiteral("#16a34a") : QStringLiteral("#374151");
  led->setStyleSheet(QStringLiteral("background:%1; border:1px solid #111; border-radius:8px;").arg(color));
}

void PestanaCelda::mostrarLeds()
{
  const QList<QJsonObject> plc = {entradas_.value("senales").toObject(), estado_.value("plc").toObject()};
  const QList<QJsonObject> robot = {entradas_.value("salidas_leidas").toObject(),
    estado_.value("robot").toObject()};
  for (auto it = ledsPlc_.begin(); it != ledsPlc_.end(); ++it) {
    ponerLed(it.value(), buscarBit(it.key(), plc));
  }
  for (auto it = ledsRobot_.begin(); it != ledsRobot_.end(); ++it) {
    ponerLed(it.value(), buscarBit(it.key(), robot));
  }
}

void PestanaCelda::refrescar()
{
  mostrarLeds();
  const QJsonObject e = estado_;
  const QString gris = QStringLiteral("color:#6b7280;");
  if (!vigente_) {
    fase_->setText(QStringLiteral("sin datos"));
    fase_->setStyleSheet(estiloFase(QStringLiteral("#6b7280")) + QStringLiteral("font-size:16px;"));
    detalle_->setText(QStringLiteral("No llega %1 (¿corre irb120_celda_robot?)").arg(TOPICO_ESTADO));
    detalle_->setStyleSheet(gris);
    enlace_->setText(QStringLiteral("Enlace RWS: —"));
    for (QLabel * l : {listo_, motivos_, fuera_, ciclico_, resultado_, contadores_, falla_, fuente_}) {
      l->setText(QStringLiteral("—"));
      l->setStyleSheet(gris);
    }
    espera_->setText(QString());
    habilitar_->setText(QStringLiteral("Habilitar celda"));
    for (QWidget * w : {static_cast<QWidget *>(habilitar_), static_cast<QWidget *>(acusar_),
        static_cast<QWidget *>(fuenteColor_), static_cast<QWidget *>(negra_),
        static_cast<QWidget *>(blanca_), static_cast<QWidget *>(noSegura_)})
    {
      w->setEnabled(false);
    }
    return;
  }

  const QString fase = e.value("fase").toString();
  fase_->setText(fase.isEmpty() ? QStringLiteral("—") : fase);
  fase_->setStyleSheet(estiloFase(colorDeFase(fase)) + QStringLiteral("font-size:18px;"));
  detalle_->setText(texto(e.value("detalle"), QString()));
  detalle_->setStyleSheet(QStringLiteral("color:%1; font-weight:bold;").arg(colorDeFase(fase)));
  const QJsonValue enlace = e.value("enlace");
  const bool enlaceBien = enlace.isBool() ? enlace.toBool() : enlace.toString() == QLatin1String("ok");
  enlace_->setText(QStringLiteral("Enlace RWS: ") + texto(enlace));
  enlace_->setStyleSheet(enlaceBien ? QStringLiteral("color:#15803d; font-weight:bold;") :
    QStringLiteral("color:#b91c1c; font-weight:bold;"));

  const bool listo = e.value("listo").toBool();
  listo_->setText(listo ? QStringLiteral("sí") : QStringLiteral("no"));
  listo_->setStyleSheet(listo ? QStringLiteral("color:#15803d; font-weight:bold;") :
    QStringLiteral("color:#b91c1c; font-weight:bold;"));
  QStringList motivos;
  for (const auto & m : e.value("motivos_no_listo").toArray()) {
    motivos << m.toString().toHtmlEscaped();
  }
  motivos_->setText(motivos.isEmpty() ? QStringLiteral("—") : motivos.join(QStringLiteral("<br>")));
  motivos_->setStyleSheet(QStringLiteral("color:#b91c1c;"));
  const int fuera = bit(e.value("fuera_de_zona"));
  fuera_->setText(siNo(fuera));
  fuera_->setStyleSheet(fuera == 1 ? QStringLiteral("color:#b91c1c; font-weight:bold;") : QString());
  ciclico_->setText(siNo(bit(e.value("ciclico"))));
  ciclico_->setStyleSheet(QString());
  resultado_->setText(texto(e.value("ultimo_resultado")));
  resultado_->setStyleSheet(QString());
  const QJsonObject c = e.value("contadores").toObject();
  contadores_->setText(QStringLiteral("negras %1 · blancas %2 · no seguras %3 · retiros %4")
    .arg(texto(c.value("negras"), QStringLiteral("0")), texto(c.value("blancas"), QStringLiteral("0")),
      texto(c.value("no_seguras"), QStringLiteral("0")), texto(c.value("retiros"), QStringLiteral("0"))));
  contadores_->setStyleSheet(QString());
  const QString falla = texto(e.value("falla"), QString());
  falla_->setText(falla.isEmpty() ? QStringLiteral("—") : falla);
  falla_->setStyleSheet(falla.isEmpty() ? QString() : QStringLiteral("color:#b91c1c; font-weight:bold;"));
  const QString fuente = e.value("fuente_color").toString();
  fuente_->setText(fuente.isEmpty() ? QStringLiteral("—") : fuente);
  fuente_->setStyleSheet(QString());

  habilitada_ = e.value("habilitada").toBool();
  habilitar_->setText(habilitada_ ? QStringLiteral("Deshabilitar") : QStringLiteral("Habilitar celda"));
  habilitar_->setEnabled(true);
  acusar_->setEnabled(fase == QLatin1String("falla") || fase == QLatin1String("emergencia") ||
    !falla.isEmpty());
  fuenteColor_->setEnabled(true);
  const int i = fuenteColor_->findData(fuente);
  if (i >= 0 && !fuenteColor_->view()->isVisible()) {
    fuenteColor_->setCurrentIndex(i);
  }

  const bool esperando = fuente == QLatin1String("manual") && fase == QLatin1String("lectura");
  for (QPushButton * b : {negra_, blanca_, noSegura_}) {
    b->setEnabled(esperando);
    b->setStyleSheet(esperando ? QStringLiteral(
        "QPushButton{background:#facc15; color:#111; font-weight:bold; padding:6px;}") : QString());
  }
  espera_->setText(esperando ?
    QStringLiteral("El robot espera el color: elegir el resultado de la caja.") :
    QStringLiteral("Solo con fuente «manual» y fase «lectura»."));
  espera_->setStyleSheet(esperando ? QStringLiteral("color:#a16207; font-weight:bold;") : gris);
}

}  // namespace irb120_rviz_panel
