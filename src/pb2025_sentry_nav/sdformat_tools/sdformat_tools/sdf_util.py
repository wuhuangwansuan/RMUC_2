import os

MODEL_URI_PREFIX = 'model://'

sdf_paths = []
if os.getenv("IGN_GAZEBO_RESOURCE_PATH") is not None:
    sdf_paths = sdf_paths+os.getenv("IGN_GAZEBO_RESOURCE_PATH").split(":")
if os.getenv("GAZEBO_MODEL_PATH") is not None:
    sdf_paths = sdf_paths+os.getenv("GAZEBO_MODEL_PATH").split(":")

def get_model_directory(model_name):
    for tmp_dir in sdf_paths:
        model_directory = os.path.join(tmp_dir, model_name)
        if(os.path.isdir(model_directory)):
            return model_directory
    return ""

# get absolute path according to uri
def parse_model_uri(uri):
    if uri.find(MODEL_URI_PREFIX) != 0:
        return ''
    tmp_uri = uri[len(MODEL_URI_PREFIX):]
    pos = tmp_uri.find('/')
    if pos == -1:
        return ''
    # NOTE: 必须在所有搜索根目录里找“实际存在的文件”，不能只按模型名取第一个匹配的
    # 模型目录：同名模型可能存在于多个资源包中，而优先级更高的那份可能不完整
    # （例如只有 model.sdf，没有 meshes/），那样会把后面完整的资源遮住。
    for tmp_dir in sdf_paths:
        model_path = os.path.join(tmp_dir, tmp_uri)
        if os.path.isfile(model_path):
            return model_path
    return ''
