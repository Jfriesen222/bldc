// SPDX-License-Identifier: GPL-3.0-or-later
// Replay the stock desktop XML + HFI overlay and the production apply / verify path offline.
#include <QCoreApplication>
#include <QFile>
#include "configparams.h"
#include "hfilab.h"
#include "vbytearray.h"

int main(int argc, char **argv) {
	QCoreApplication app(argc, argv);
	if (argc != 2)
		return 2;
	ConfigParams p;
	if (!p.loadParamsXml(argv[1]) || !HfiLab::applyOverlay(&p, true))
		return 3;
	QFile input;
	if (!input.open(stdin, QIODevice::ReadOnly))
		return 4;
	while (!input.atEnd()) {
		auto f = input.readLine().trimmed().split(' ');
		if (f.size() == 1 && f.first().isEmpty())
			continue;
		if (f.size() != 3 && f.size() != 4)
			return 5;
		VByteArray src(QByteArray::fromHex(f[1]));
		if (src.size() != 509 || !p.deSerialize(src) || !src.isEmpty())
			return 6;
		int result = 0;
		HFI_SAT_STATUS st;
		QString message;
		if (f[2] != "-") {
			QByteArray packet = QByteArray::fromHex(f[2]);
			if (!HfiLab::parseReply(packet, &st, &message)) {
				qWarning() << f[0] << message << packet.toHex();
				return 7;
			}
			if (st.state != HfiLab::StateSuccess)
				result = st.result;
			else if (st.op == HfiLab::OpFlux) {
				if (!HfiLab::FluxResult(st).apply(&p))
					result = -1;
			} else if (st.op == HfiLab::OpCalibrate) {
				int mode = p.getParamEnum("foc_sensor_mode");
				if (mode != 0 && mode != HfiLab::sensorMode)
					result = -2;
				else if (!HfiLab::applyProfile(&p, st) || !HfiLab::referenceFits(&p))
					result = -3;
			} else
				return 8;
		}
		ConfigParams written;
		written = p;
		VByteArray dst;
		p.serialize(dst);
		VByteArray copy(f.size() == 4 ? QByteArray::fromHex(f[3]) : QByteArray(dst));
		if (dst.size() != 509 || !p.deSerialize(copy) || !copy.isEmpty())
			return 9;
		for (const auto &k : p.checkDifference(&written)) {
			if (!k.startsWith("foc_offsets_")) {
				qWarning() << f[0] << "readback mismatch" << k;
				result = -4;
			}
		}
		printf("%s %d %s %.6g %.6g %.6g %.6g %.6g %.6g %d %d %d %.7g %.6g %.6g %.8g\n", f[0].constData(),
		       result, dst.toHex().constData(), p.getParamDouble("foc_hfi_sat_gain"),
		       p.getParamDouble("foc_hfi_sat_scale"), p.getParamDouble("l_max_duty"),
		       p.getParamDouble("foc_current_kp"), p.getParamDouble("foc_current_ki"),
		       p.getParamDouble("foc_dt_us"), p.getParamEnum("foc_observer_type"),
		       p.getParamEnum("foc_sensor_mode"), p.getParamInt("foc_hfi_sat_mode"),
		       p.getParamDouble("foc_motor_r"), p.getParamDouble("l_in_current_min"),
		       p.getParamDouble("l_in_current_max"), p.getParamDouble("foc_observer_gain"));
	}
	return 0;
}
