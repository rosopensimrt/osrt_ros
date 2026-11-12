#include <osrt_ros/osim_to_urdf.h>
#include <rviz/robot/robot.h>
#include <rviz/display.h>

#include <rviz/properties/string_property.h>
#include <rviz/properties/float_property.h>
#include <rviz/properties/bool_property.h>
#include <rviz/default_plugin/robot_model_display.h>
//#include <tinyxml2.h>
//#include "osrt_rviz_plugin.moc"
#include <QObject>
#include <QTimer>
#include <QFileDialog>
#include <rviz/display_context.h>
#include "osim_rviz_filep.h"

namespace osrt_rviz
{
	//virtual void load() override
	//{
	//	tinyxml2::XMLDocument* modified_urdf = create_model("some_path"); //maybe i load this from a custom property right?

	//}
	class OsimModelDisplay : public rviz::RobotModelDisplay
	{
		FileProperty* robot_description_property_;
		DirectoryProperty* geometries_path_property_;
		// Follow the model selected in rqt_acquisition (2026-11-12): if enabled, the model path is taken
		// from a ROS parameter (default /rqt_acquisition/model_path) instead of the saved .rviz value,
		// and the display reloads when that parameter changes.
		rviz::BoolProperty* follow_param_property_;
		rviz::StringProperty* model_param_property_;
		QTimer* param_timer_;
		std::string model_path_from_param();
		public:
		OsimModelDisplay();
		~OsimModelDisplay() override;
		using Display::load;

		private Q_SLOTS:
			void updateVisualVisible();
		void updateCollisionVisible();
		void updateTfPrefix();
		void updateAlpha();
		void updateRobotDescription();

		protected:

		virtual void load() override;

	};
}
