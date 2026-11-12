#include <filesystem>
#include <osrt_ros/osim_rviz_plugin.h>
#include <osrt_ros/osim_to_urdf.h>
#include <rviz/display_context.h>
#include <rviz/robot/tf_link_updater.h>
#include <rviz/robot/robot_link.h>
#include <tinyxml2.h>
#include <ros/param.h>


namespace osrt_rviz {

	FileProperty::~FileProperty(){} //anchor for vtable
	DirectoryProperty::~DirectoryProperty(){} //anchor for vtable
	OsimModelDisplay::OsimModelDisplay()
	{
		delete rviz::RobotModelDisplay::robot_description_property_;
		robot_description_property_ = new osrt_rviz::FileProperty("Osim model path", "/srv/host_data/fk.osim", "Path for the .osim model", this, SLOT(updateRobotDescription()), this);
		geometries_path_property_ = new osrt_rviz::DirectoryProperty("Osim model geometries path", "/srv/data/geometry_v3.3", "Path for the .osim model geometry meshes", this, SLOT(updateRobotDescription()), this);
		follow_param_property_ = new rviz::BoolProperty("Model from ROS param", true, "Use the model path in the ROS parameter below (the model selected in rqt_acquisition) instead of 'Osim model path'.", this, SLOT(updateRobotDescription()), this);
		model_param_property_ = new rviz::StringProperty("Model path param", "/rqt_acquisition/model_path", "ROS parameter holding the .osim model path", this, SLOT(updateRobotDescription()), this);
		// reload when the selected model changes while RViz is running (checked every 2 s, cheap)
		param_timer_ = new QTimer(this);
		QObject::connect(param_timer_, &QTimer::timeout, this, [this]() {
			if (!isEnabled() || !follow_param_property_->getBool())
				return;
			std::string p = model_path_from_param();
			if (!p.empty() && p != robot_description_property_->getStdString() && std::filesystem::exists(p))
				load();
		});
		param_timer_->start(2000);
		//connect(robot_description_property_, &FileProperty::changed, this, &OsimModelDisplay::load);
		//robot_description_property_->setDescription("Path for .osim model");
		//robot_description_property_->setString("/srv/host_data/fk.osim");
		//robot_description_property_->setName("Osim model path:");

		/*=
			new rviz::StringProperty("Robot Description", "robot_description",
					"Name of the parameter to search for to load the robot description.", this,
					&OsimModelDisplay::updateRobotDescription);
		*/
	}
	OsimModelDisplay::~OsimModelDisplay()
	{


	}
	void OsimModelDisplay::updateAlpha()
	{
		robot_->setAlpha(alpha_property_->getFloat());
		context_->queueRender();
	}

	void OsimModelDisplay::updateRobotDescription()
	{
		if (isEnabled())
			load();
	}

	void OsimModelDisplay::updateVisualVisible()
	{
		robot_->setVisualVisible(visual_enabled_property_->getValue().toBool());
		context_->queueRender();
	}

	void OsimModelDisplay::updateCollisionVisible()
	{
		robot_->setCollisionVisible(collision_enabled_property_->getValue().toBool());
		context_->queueRender();
	}

	void OsimModelDisplay::updateTfPrefix()
	{
		clearStatuses();
		context_->queueRender();
	}

	void linkUpdaterStatusFunction(rviz::StatusProperty::Level level,
			const std::string& link_name,
			const std::string& text,
			OsimModelDisplay* display)
	{
		display->setStatus(level, QString::fromStdString(link_name), QString::fromStdString(text));
	}


	std::string OsimModelDisplay::model_path_from_param()
	{
		std::string p;
		if (ros::param::get(model_param_property_->getStdString(), p))
			return p;
		return "";
	}

	void OsimModelDisplay::load()
	{
		clearStatuses();
		context_->queueRender();

		// Follow the model selected in rqt: copy the parameter value into the shown property
		// (signals blocked so this does not trigger another load). Falls back to the property value.
		if (follow_param_property_->getBool())
		{
			std::string p = model_path_from_param();
			if (p.empty())
				setStatus(rviz::StatusProperty::Warn, "Model param",
						QString("Parameter [%1] not set, using 'Osim model path'.").arg(model_param_property_->getString()));
			else if (p != robot_description_property_->getStdString())
			{
				robot_description_property_->blockSignals(true);
				robot_description_property_->setString(QString::fromStdString(p));
				robot_description_property_->blockSignals(false);
			}
		}

		std::string file_path, content; //
		try
		{
			if (!std::filesystem::exists(robot_description_property_->getStdString()))
			{
					clear();
					setStatus(rviz::StatusProperty::Error, "OSIM",
							QString("File [%1] does not exist.")
							.arg(robot_description_property_->getString()));
					// try again in a second
					QTimer::singleShot(1000, this, &OsimModelDisplay::updateRobotDescription);
					return;
			}
			else
				file_path = robot_description_property_->getStdString();
		}
		catch (const ros::InvalidNameException& e)
		{
			clear();
			setStatus(rviz::StatusProperty::Error, "OSIM",
					QString("Invalid parameter name: %1.\n%2")
					.arg(robot_description_property_->getString(), e.what()));
			return;
		}
		
		std::string dir_path; //
		try
		{
			if (!std::filesystem::exists(geometries_path_property_->getStdString()))
			{
					clear();
					setStatus(rviz::StatusProperty::Error, "OSIM",
							QString("Directory [%1] does not exist.")
							.arg(geometries_path_property_->getString()));
					// try again in a second
					QTimer::singleShot(1000, this, &OsimModelDisplay::updateRobotDescription);
					return;
			}
			else
				dir_path = geometries_path_property_->getStdString();
		}
		catch (const ros::InvalidNameException& e)
		{
			clear();
			setStatus(rviz::StatusProperty::Error, "OSIM",
					QString("Invalid parameter name: %1.\n%2")
					.arg(geometries_path_property_->getString(), e.what()));
			return;
		}

		/// we need to generate content which will be the actual urdf conversion!
		///
		tinyxml2::XMLDocument* conv_urdf = OsimToUrdf::create_model(file_path, dir_path);
		tinyxml2::XMLPrinter printer;
		conv_urdf->Print(&printer);
		content = printer.CStr();


		if (content == robot_description_)
		{
			return;
		}

		robot_description_ = content;

		urdf::Model descr;




		if (!descr.initString(robot_description_))
		{
			clear();
			setStatus(rviz::StatusProperty::Error, "URDF", "Failed to parse Converted URDF model!");
			return;
		}

		setStatus(rviz::StatusProperty::Ok, "URDF", "Converted URDF parsed OK");
		robot_->load(descr);
		std::stringstream ss;
		for (const auto& name_link_pair : robot_->getLinks())
		{
			const std::string& err = name_link_pair.second->getGeometryErrors();
			if (!err.empty())
				ss << "\n• for link '" << name_link_pair.first << "':\n" << err;
		}
		if (ss.tellp())
			setStatus(rviz::StatusProperty::Error, "URDF",
					QString("Errors loading geometries:").append(ss.str().c_str()));

		robot_->update(rviz::TFLinkUpdater(context_->getFrameManager(),
					boost::bind(linkUpdaterStatusFunction, boost::placeholders::_1,
						boost::placeholders::_2, boost::placeholders::_3, this),
					tf_prefix_property_->getStdString()));
	}





}
//plugin export macro
#include <pluginlib/class_list_macros.h>
PLUGINLIB_EXPORT_CLASS(osrt_rviz::OsimModelDisplay, rviz::Display)

