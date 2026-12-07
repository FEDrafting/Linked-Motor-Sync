using System;
using System.IO;
using System.Reflection;
using System.Xml.Linq;
using System.Xml.Schema;
using System.IO.Compression;

internal static class ValidatePackage
{
    private static string sdk_path = @"C:\Program Files (x86)\ABB\RobotStudio 2025\Bin";

    public static int Main(string[] arguments)
    {
        if (arguments.Length < 1) throw new ArgumentException("Expected a package path.");
        if (arguments.Length > 2) throw new ArgumentException("Expected at most two arguments.");
        if (arguments.Length == 2) sdk_path = arguments[1];
        if (!File.Exists(arguments[0])) throw new FileNotFoundException(arguments[0]);
        AppDomain.CurrentDomain.AssemblyResolve += resolve_assembly;
        validate_registration(arguments[0]);
        Assembly assembly = Assembly.LoadFrom(Path.Combine(sdk_path,
            "RobotStudio.UI.Packages.dll"));
        Type reader = assembly.GetType("RobotStudioServices.RspakMetadata", true);
        MethodInfo extract = reader.GetMethod("ExtractMetadata");
        if (extract == null) throw new MissingMethodException(reader.FullName, "ExtractMetadata");
        int error_count = 0;
        Action<string> trace = delegate(string message)
        {
            error_count++;
            Console.Error.WriteLine(message);
        };
        using (FileStream stream = File.OpenRead(arguments[0]))
        {
            object[] inputs = { stream, Path.GetFileName(arguments[0]),
                File.GetLastWriteTime(arguments[0]), null, null, trace };
            XElement metadata = (XElement)extract.Invoke(null, inputs);
            if (metadata == null) throw new InvalidDataException("Reader rejected metadata.");
            if (error_count != 0) throw new InvalidDataException("Reader reported errors.");
            Console.WriteLine(metadata);
        }
        Type helper = assembly.GetType("RobotStudio.UI.Packages.PackageHelper", true);
        BindingFlags flags = BindingFlags.NonPublic | BindingFlags.Static;
        MethodInfo parse = helper.GetMethod("InstallablePackageFromRspak", flags);
        if (parse == null) throw new MissingMethodException(helper.FullName, "Parse package");
        Type source_type = parse.GetParameters()[1].ParameterType;
        object source = Enum.Parse(source_type, "Local", false);
        object package = parse.Invoke(null, new object[] { arguments[0], source, true });
        if (package == null) throw new InvalidDataException("Installer parser rejected package.");
        Console.WriteLine("PASS: RobotStudio 2025.5 installer package parser " +
            "accepted the archive.");
        return 0;
    }

    private static void validate_registration(string path)
    {
        if (path == null) throw new ArgumentNullException("path");
        if (!File.Exists(path)) throw new FileNotFoundException(path);
        string schemas_path = Path.Combine(Path.GetDirectoryName(sdk_path), "Schemas");
        XmlSchemaSet schemas = new XmlSchemaSet();
        schemas.Add("urn:abb-robotics-robotstudio-addin",
            Path.Combine(schemas_path, "RobotStudioAddin.xsd"));
        int registrations = 0;
        using (ZipArchive archive = ZipFile.OpenRead(path))
        {
            if (archive.Entries.Count > 32) throw new InvalidDataException("Too many entries.");
            for (int index = 0; index < archive.Entries.Count; index++)
            {
                ZipArchiveEntry entry = archive.Entries[index];
                if (!entry.Name.EndsWith(".rsaddin", StringComparison.Ordinal)) continue;
                using (Stream stream = entry.Open())
                {
                    XDocument document = XDocument.Load(stream);
                    document.Validate(schemas, delegate(object sender, ValidationEventArgs error)
                    {
                        throw new InvalidDataException(error.Message);
                    });
                }
                registrations++;
            }
        }
        if (registrations != 1) throw new InvalidDataException("Expected one add-in registration.");
        Console.WriteLine("PASS: Registration validates against the installed SDK schema.");
    }

    private static Assembly resolve_assembly(object sender, ResolveEventArgs arguments)
    {
        if (arguments == null) throw new ArgumentNullException("arguments");
        string name = new AssemblyName(arguments.Name).Name;
        if (string.IsNullOrEmpty(name)) throw new InvalidDataException("Empty assembly name.");
        string path = Path.Combine(sdk_path, name + ".dll");
        return File.Exists(path) ? Assembly.LoadFrom(path) : null;
    }
}
