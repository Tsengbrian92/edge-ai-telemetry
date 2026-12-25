#include <rcl/error_handling.h>
#include <rcl/rcl.h>
#include <rmw/qos_profiles.h>
#include <rosidl_runtime_c/string_functions.h>
#include <uav_interfaces/msg/telemetry.h>
#include <uav_interfaces/msg/command_request.h>
#include <uav_interfaces/msg/command_result.h>
#include <uav_interfaces/msg/mission_state.h>
#include <uav_interfaces/msg/log_batch.h>
#include <rosidl_runtime_c/primitives_sequence_functions.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
typedef struct { rcl_context_t context; rcl_node_t node; rcl_publisher_t publisher; rcl_publisher_t result; rcl_publisher_t mission; rcl_publisher_t logs; rcl_subscription_t request; uav_interfaces__msg__Telemetry msg; } Native;
void *uav_dds_open(const char *uav, const char *session, unsigned char sysid) {
 Native *n=calloc(1,sizeof(*n)); if(!n)return NULL;
 n->context=rcl_get_zero_initialized_context();
 rcl_allocator_t a=rcl_get_default_allocator();
 rcl_init_options_t opts=rcl_get_zero_initialized_init_options();
 if(rcl_init_options_init(&opts,a)!=RCL_RET_OK) goto fail;
 rcl_ret_t rc=rcl_init(0,NULL,&opts,&n->context);
 if(rcl_init_options_fini(&opts)!=RCL_RET_OK) goto fail;
 if(rc!=RCL_RET_OK) goto fail;
 n->node=rcl_get_zero_initialized_node();
 rcl_node_options_t no=rcl_node_get_default_options();
 char name[100];snprintf(name,sizeof(name),"drone_%s",uav);
 if(rcl_node_init(&n->node,name,"/",&n->context,&no)!=RCL_RET_OK)goto fail;
 n->publisher=rcl_get_zero_initialized_publisher();
 rcl_publisher_options_t po=rcl_publisher_get_default_options();
 po.qos=rmw_qos_profile_sensor_data;po.qos.depth=10;
 if(rcl_publisher_init(&n->publisher,&n->node,ROSIDL_GET_MSG_TYPE_SUPPORT(uav_interfaces,msg,Telemetry),"/uav/v2/telemetry",&po)!=RCL_RET_OK)goto fail;
 if(!uav_interfaces__msg__Telemetry__init(&n->msg))goto fail;
 n->msg.version=2;n->msg.system_id=sysid;
 if(!rosidl_runtime_c__String__assign(&n->msg.uav_id,uav)||!rosidl_runtime_c__String__assign(&n->msg.session_id,session))goto fail;
 n->result=rcl_get_zero_initialized_publisher();
 rcl_publisher_options_t ro=rcl_publisher_get_default_options();ro.qos.depth=32;
 if(rcl_publisher_init(&n->result,&n->node,ROSIDL_GET_MSG_TYPE_SUPPORT(uav_interfaces,msg,CommandResult),"/uav/v2/result",&ro)!=RCL_RET_OK)goto fail;
 n->request=rcl_get_zero_initialized_subscription();
 rcl_subscription_options_t so=rcl_subscription_get_default_options();so.qos.depth=32;
 if(rcl_subscription_init(&n->request,&n->node,ROSIDL_GET_MSG_TYPE_SUPPORT(uav_interfaces,msg,CommandRequest),"/uav/v2/request",&so)!=RCL_RET_OK)goto fail;
 n->mission=rcl_get_zero_initialized_publisher();n->logs=rcl_get_zero_initialized_publisher();
 if(rcl_publisher_init(&n->mission,&n->node,ROSIDL_GET_MSG_TYPE_SUPPORT(uav_interfaces,msg,MissionState),"/uav/v2/mission",&ro)!=RCL_RET_OK)goto fail;
 if(rcl_publisher_init(&n->logs,&n->node,ROSIDL_GET_MSG_TYPE_SUPPORT(uav_interfaces,msg,LogBatch),"/uav/v2/logs",&ro)!=RCL_RET_OK)goto fail;
 return n;
 fail: fprintf(stderr,"native DDS initialization failed: %s\n",rcl_get_error_string().str);free(n);return NULL;
}
int uav_dds_publish(void *handle, unsigned long long sequence, unsigned long long timestamp,
 unsigned char connected,unsigned char position_valid,double lat,double lon,double amsl,double relative,
 unsigned char battery_valid,float battery,float voltage,float current,
 unsigned char armed_valid,unsigned char armed,const char *mode,float speed,float roll,float pitch,float yaw,uint8_t heading_valid,int16_t heading,uint8_t gps_valid,const char*gps_fix,uint8_t satellites,float hdop,uint8_t home_valid,double home_lat,double home_lon,double home_alt,float airspeed,float climb) {
 Native *n=handle;uav_interfaces__msg__Telemetry *m=&n->msg;
 m->sequence=sequence;m->timestamp_ms=timestamp;m->connected=connected;m->position_valid=position_valid;
 m->latitude_deg=lat;m->longitude_deg=lon;m->altitude_amsl_m=amsl;m->altitude_relative_m=relative;
 m->battery_valid=battery_valid;m->battery_percent=battery;m->battery_voltage_v=voltage;m->battery_current_a=current;
 m->armed_valid=armed_valid;m->armed=armed;m->groundspeed_m_s=speed;m->roll_deg=roll;m->pitch_deg=pitch;m->yaw_deg=yaw;
 m->heading_valid=heading_valid;m->heading_deg=heading;m->gps_valid=gps_valid;m->gps_satellites=satellites;m->gps_hdop=hdop;
 m->home_valid=home_valid;m->home_latitude_deg=home_lat;m->home_longitude_deg=home_lon;m->home_altitude_m=home_alt;m->airspeed_m_s=airspeed;m->climb_m_s=climb;
 if(!rosidl_runtime_c__String__assign(&m->gps_fix,gps_fix))return -1;
 if(!rosidl_runtime_c__String__assign(&m->mode,mode))return -1;
 return rcl_publish(&n->publisher,m,NULL);
}
void uav_dds_close(void *handle){
 Native*n=handle;uav_interfaces__msg__Telemetry__fini(&n->msg);
 rcl_ret_t rc=rcl_subscription_fini(&n->request,&n->node);rc=rcl_publisher_fini(&n->result,&n->node);rc=rcl_publisher_fini(&n->publisher,&n->node);(void)rc;
 rc=rcl_publisher_fini(&n->mission,&n->node);rc=rcl_publisher_fini(&n->logs,&n->node);rc=rcl_node_fini(&n->node);rc=rcl_shutdown(&n->context);rc=rcl_context_fini(&n->context);(void)rc;free(n);
}

typedef struct {
 char uav[65],session[129],id[65],operation[33];
 uint64_t expires; uint32_t timeout; uint8_t position,altitude,sequence;
 double lat,lon,alt;uint16_t seq;uint8_t takeoff,rtl;double takeoff_alt;uint16_t count;double lats[120],lons[120],alts[120];char log_target[9];
} Request;
int uav_dds_take(void*handle,Request*out){
 Native*n=handle;uav_interfaces__msg__CommandRequest m;
 if(!uav_interfaces__msg__CommandRequest__init(&m))return -1;
 rcl_ret_t rc=rcl_take(&n->request,&m,NULL,NULL);
 if(rc==RCL_RET_OK){
  if(m.version!=2||strlen(m.uav_id.data)!=m.uav_id.size||strlen(m.target_session.data)!=m.target_session.size||strlen(m.request_id.data)!=m.request_id.size||strlen(m.operation.data)!=m.operation.size||m.log_target.size>8||strlen(m.log_target.data)!=m.log_target.size||m.uav_id.size>64||m.target_session.size>128||m.request_id.size>64||m.operation.size>32){uav_interfaces__msg__CommandRequest__fini(&m);return -2;}
  snprintf(out->uav,65,"%s",m.uav_id.data);snprintf(out->session,129,"%s",m.target_session.data);
  snprintf(out->id,65,"%s",m.request_id.data);snprintf(out->operation,33,"%s",m.operation.data);
  out->expires=m.expires_ms;out->timeout=m.timeout_ms;out->position=m.has_position;
  out->altitude=m.has_altitude;out->sequence=m.has_sequence;out->lat=m.latitude_deg;
  out->lon=m.longitude_deg;out->alt=m.altitude_m;out->seq=m.waypoint_sequence;
  out->takeoff=m.include_takeoff;out->rtl=m.include_rtl;out->takeoff_alt=m.takeoff_altitude_m;out->count=m.waypoint_count;
  memcpy(out->lats,m.waypoint_latitudes,sizeof(out->lats));memcpy(out->lons,m.waypoint_longitudes,sizeof(out->lons));memcpy(out->alts,m.waypoint_altitudes,sizeof(out->alts));
  snprintf(out->log_target,9,"%.8s",m.log_target.data);
 }
 uav_interfaces__msg__CommandRequest__fini(&m);
 return rc==RCL_RET_OK?1:rc==RCL_RET_SUBSCRIPTION_TAKE_FAILED?0:-1;
}
int uav_dds_result(void*handle,const char*id,uint64_t ts,uint8_t ok,const char*state,const char*error,const char*ack,uint8_t sysid){
 Native*n=handle;uav_interfaces__msg__CommandResult m;
 if(!uav_interfaces__msg__CommandResult__init(&m))return -1;
 m.version=2;m.timestamp_ms=ts;m.ok=ok;m.system_id=sysid;
 rosidl_runtime_c__String__assign(&m.uav_id,n->msg.uav_id.data);
 rosidl_runtime_c__String__assign(&m.session_id,n->msg.session_id.data);
 rosidl_runtime_c__String__assign(&m.request_id,id);rosidl_runtime_c__String__assign(&m.state,state);
 rosidl_runtime_c__String__assign(&m.error,error);rosidl_runtime_c__String__assign(&m.ack_result,ack);
 rcl_ret_t rc=rcl_publish(&n->result,&m,NULL);uav_interfaces__msg__CommandResult__fini(&m);return rc;
}

typedef struct{uint16_t seq,command;double lat,lon,alt;} Point;
int uav_dds_mission(void*handle,uint64_t seq,uint64_t ts,int32_t current,uint16_t count,const Point*points){
 Native*n=handle;uav_interfaces__msg__MissionState m;if(!uav_interfaces__msg__MissionState__init(&m))return -1;
 m.version=2;m.sequence=seq;m.timestamp_ms=ts;m.current_valid=current>=0;m.current_sequence=current<0?0:current;m.count=count>128?128:count;
 rosidl_runtime_c__String__assign(&m.uav_id,n->msg.uav_id.data);rosidl_runtime_c__String__assign(&m.session_id,n->msg.session_id.data);
 for(int i=0;i<m.count;i++){m.item_sequence[i]=points[i].seq;m.command[i]=points[i].command;m.latitude_deg[i]=points[i].lat;m.longitude_deg[i]=points[i].lon;m.altitude_m[i]=points[i].alt;}
 int rc=rcl_publish(&n->mission,&m,NULL);uav_interfaces__msg__MissionState__fini(&m);return rc;
}
int uav_dds_logs(void*handle,uint64_t seq,uint64_t ts,const char*category,uint16_t count,const uint64_t*times,const char*const*levels,const char*const*messages){
 Native*n=handle;uav_interfaces__msg__LogBatch m;if(!uav_interfaces__msg__LogBatch__init(&m))return -1;
 m.version=2;m.sequence=seq;m.timestamp_ms=ts;
 rosidl_runtime_c__String__assign(&m.uav_id,n->msg.uav_id.data);rosidl_runtime_c__String__assign(&m.session_id,n->msg.session_id.data);rosidl_runtime_c__String__assign(&m.category,category);
 rosidl_runtime_c__uint64__Sequence__init(&m.entry_timestamps,count);
 rosidl_runtime_c__String__Sequence__init(&m.entry_levels,count);rosidl_runtime_c__String__Sequence__init(&m.entry_messages,count);
 for(int i=0;i<count;i++){m.entry_timestamps.data[i]=times[i];rosidl_runtime_c__String__assign(&m.entry_levels.data[i],levels[i]);rosidl_runtime_c__String__assign(&m.entry_messages.data[i],messages[i]);}
 int rc=rcl_publish(&n->logs,&m,NULL);uav_interfaces__msg__LogBatch__fini(&m);return rc;
}
